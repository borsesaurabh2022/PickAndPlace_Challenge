"""The pick-and-place cycle for one part. It talks to the robot only through RobotInterface.

    wait for the part -> above the part -> down -> grip + check (retries) -> up
    -> above the place position -> down -> release -> up -> home

An emergency stop aborts the cycle at any step and locks it until reset() is called.
"""

import logging
import time
from dataclasses import dataclass, replace
from enum import Enum
from pathlib import Path
from typing import Callable

import yaml

from pickplace.calibration.poses import PickTarget
from pickplace.errors import ErrorCode, InputError
from pickplace.pose import Pose
from pickplace.robot.interface import PART_PRESENT, EmergencyStopError, RobotError, RobotInterface

log = logging.getLogger(__name__)

DEFAULT_CELL_FILE = Path(__file__).resolve().parents[2] / "config" / "cell.yaml"


@dataclass(frozen=True)
class CellConfig:
    home: Pose
    place: Pose
    place_approach_offset: float = 50.0
    part_timeout_s: float = 3.0
    part_poll_s: float = 0.1
    grip_retries: int = 2

    def __post_init__(self):
        if self.place_approach_offset <= 0 or self.part_timeout_s <= 0 or self.part_poll_s <= 0:
            raise InputError(ErrorCode.INVALID_CONFIG,
                             "Place approach offset, part timeout and poll time must be positive")
        if self.grip_retries < 0:
            raise InputError(ErrorCode.INVALID_CONFIG,
                             f"Grip retries must be 0 or more (got {self.grip_retries})")

    @classmethod
    def from_file(cls, path=DEFAULT_CELL_FILE) -> "CellConfig":
        path = Path(path)
        if not path.is_file():
            raise InputError(ErrorCode.CONFIG_MISSING, f"Cell config not found: {path}")
        try:
            data = yaml.safe_load(path.read_text())
            data["home"] = Pose(**data["home"])
            data["place"] = Pose(**data["place"])
            return cls(**data)
        except (yaml.YAMLError, KeyError, TypeError) as error:
            raise InputError(ErrorCode.INVALID_CONFIG, f"Cell config is not valid: {path}") from error


class CycleStatus(Enum):
    SUCCESS = "success"  # part placed, robot back home
    SKIPPED = "skipped"  # grip failed on every attempt: alarm raised, robot back home
    TIMEOUT = "timeout"  # no part arrived in time, the robot did not move
    ABORTED = "aborted"  # emergency stop: robot stopped where it was, cycle locked
    FAULT = "fault"  # robot refused a command, e.g. an unreachable pose: alarm raised


@dataclass(frozen=True)
class CycleResult:
    part_id: int
    status: CycleStatus
    grip_attempts: int = 0
    message: str = ""


class PickPlaceCycle:
    def __init__(self, robot: RobotInterface, cell: CellConfig,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep):
        self.robot = robot
        self.cell = cell
        self.locked = False  # set by an emergency stop, cleared only by reset()
        self.step = ""  # the step being executed, for messages
        self._needs_homing = False
        self._clock = clock  # tests pass a fake clock and sleep, so timeouts take no real time
        self._sleep = sleep
        self._part_id = 0
        self._attempts = 0

    def run(self, target: PickTarget) -> CycleResult:
        """Pick one part and place it. Never raises for robot problems: see the result instead."""
        if self.locked:
            raise EmergencyStopError("Cycle locked after an emergency stop, reset required")
        self._part_id, self._attempts = target.part_id, 0
        try:
            if self._needs_homing:
                self._step("return home after the reset", self.robot.move_joint, self.cell.home)
                self._needs_homing = False
            if not self._wait_for_part():
                message = f"[{ErrorCode.PART_TIMEOUT.value}] : No part within {self.cell.part_timeout_s:g} s"
                log.warning("Part %d: %s", target.part_id, message)
                return CycleResult(target.part_id, CycleStatus.TIMEOUT, 0, message)

            if not self._pick(target):
                message = f"Part {target.part_id} not gripped after {self._attempts} attempts, skipped"
                self.robot.raise_alarm(ErrorCode.GRIP_FAILED, message)
                self._step("return home", self.robot.move_joint, self.cell.home)
                return CycleResult(target.part_id, CycleStatus.SKIPPED, self._attempts, message)

            self._place()
            self._step("return home", self.robot.move_joint, self.cell.home)
            log.info("Part %d: placed (grip attempts: %d)", target.part_id, self._attempts)
            return CycleResult(target.part_id, CycleStatus.SUCCESS, self._attempts)

        except EmergencyStopError as error:
            self.locked = True
            self._stop()
            message = f"{error} (step: {self.step})"
            log.error("Part %d: aborted, %s", target.part_id, message)
            return CycleResult(target.part_id, CycleStatus.ABORTED, self._attempts, message)
        except RobotError as error:
            self._stop()
            message = f"{error} (step: {self.step})"
            self.robot.raise_alarm(error.code, message)
            return CycleResult(target.part_id, CycleStatus.FAULT, self._attempts, message)

    def reset(self) -> None:
        """Operator acknowledgement after the E-stop was released; the next cycle starts at home."""
        self.robot.reset()  # refuses while the E-stop is still pressed
        self.locked = False
        self._needs_homing = True
        log.info("Cycle reset: the next cycle starts by returning home")

    def _wait_for_part(self) -> bool:
        self.step = "wait for the part"
        deadline = self._clock() + self.cell.part_timeout_s
        while True:
            self._check_estop()
            if self.robot.read_input(PART_PRESENT):
                return True
            if self._clock() >= deadline:
                return False
            self._sleep(self.cell.part_poll_s)

    def _pick(self, target: PickTarget) -> bool:
        """Grip the part, with retries. On success the part is lifted to the approach pose."""
        self._step("open the gripper", self.robot.open_gripper)
        self._step("move above the part", self.robot.move_joint, target.approach)
        for attempt in range(1, self.cell.grip_retries + 2):
            self._attempts = attempt
            self._step("move down to the part", self.robot.move_linear, target.pick)
            self._step("close the gripper", self.robot.close_gripper)
            if self.robot.gripper_holds_part():
                self._step("lift the part", self.robot.move_linear, target.approach)
                return True
            log.warning("Part %d: grip check failed (attempt %d of %d)",
                        target.part_id, attempt, self.cell.grip_retries + 1)
            # release first, so a half-gripped part is not dragged along, then try again
            self._step("open the gripper", self.robot.open_gripper)
            self._step("lift for a new attempt", self.robot.move_linear, target.approach)
        return False

    def _place(self) -> None:
        place = self.cell.place
        above = replace(place, z=place.z + self.cell.place_approach_offset)
        self._step("move above the place position", self.robot.move_joint, above)
        self._step("lower the part", self.robot.move_linear, place)
        self._step("release the part", self.robot.open_gripper)
        self._step("lift from the place position", self.robot.move_linear, above)

    def _step(self, name: str, command, *args) -> None:
        """Run one robot command, after making sure the E-stop is not pressed."""
        self.step = name
        self._check_estop()
        log.info("Part %d: %s", self._part_id, name)
        command(*args)

    def _check_estop(self) -> None:
        if self.robot.estop_active():
            raise EmergencyStopError()

    def _stop(self) -> None:
        try:
            self.robot.stop()
        except RobotError:
            log.exception("Robot stop command failed")
