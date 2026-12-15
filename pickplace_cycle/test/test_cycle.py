# Licensed under MIT. See LICENSE file. Copyright Saurabh Borse.
"""The pick-and-place cycle without hardware: a successful cycle, a failed grip and an emergency stop.

The real cycle_node (the behavior tree) runs against the fake robot, and a fake calibration hands it two parts.
"""

import itertools
import os
import signal
import subprocess
import tempfile
import time

from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_prefix
import pytest
import rclpy
from rclpy.action import ActionClient
from rclpy.executors import MultiThreadedExecutor
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy
from rclpy.qos import QoSProfile
from std_msgs.msg import Bool
from std_srvs.srv import Trigger

from pickplace_msgs.action import RunCycle
from pickplace_msgs.msg import Alarm
from pickplace_msgs.msg import ErrorCodes
from pickplace_msgs.msg import PickTarget
from pickplace_msgs.srv import GetPickTargets
from pickplace_robot.robot_node import RobotNode

HOME = (0.2, 0.2, 0.25)  # cycle_node's default home pose, m
PARTS = {1: (0.20, -0.10), 2: (0.25, 0.05)}  # part id: robot x, y in m
FAST = [Parameter("joint_speed", value=1.0), Parameter("linear_speed", value=0.25)]  # m/s, a part takes ~2 s
namespaces = itertools.count()


def pick_target(part_id, x, y):
    target = PickTarget()
    target.detection.part_id = part_id
    for pose, z in ((target.pick, 0.020), (target.approach, 0.070)):
        pose.position.x, pose.position.y, pose.position.z = x, y, z
        pose.orientation.x, pose.orientation.w = 1.0, 0.0  # tool pointing down, yaw 0
    target.in_calibrated_area = True
    return target


class Cell:
    """The fake robot and a fake calibration in this process, the real cycle_node as a process of its own."""

    def __init__(self, grip_results=()):
        namespace = f"/test_cycle_{os.getpid()}_{next(namespaces)}"  # away from cells running on the machine
        scripted = [Parameter("grip_results", value=list(grip_results))] if grip_results else []
        self.robot_node = RobotNode(namespace=namespace, parameter_overrides=FAST + scripted)
        self.robot = self.robot_node.robot  # the FakeRobot behind the node
        self.tester = rclpy.create_node("tester", namespace=namespace)
        self.tester.create_service(GetPickTargets, "get_pick_targets", self.get_pick_targets_cb)
        self.alarms = []
        latched = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.tester.create_subscription(Alarm, "alarm", self.alarms.append, latched)
        self.estop = self.tester.create_publisher(Bool, "estop", 10)
        self.reset = self.tester.create_client(Trigger, "reset")
        self.run_cycle = ActionClient(self.tester, RunCycle, "run_cycle")
        self.executor = MultiThreadedExecutor()
        self.executor.add_node(self.robot_node)
        self.executor.add_node(self.tester)

        self.log = tempfile.TemporaryFile(mode="w+")
        executable = os.path.join(get_package_prefix("pickplace_cycle"), "lib", "pickplace_cycle", "cycle_node")
        self.cycle = subprocess.Popen(
            [executable, "--ros-args", "-r", f"__ns:={namespace}", "-p", "groot_port:=0"],
            stdout=self.log,
            stderr=subprocess.STDOUT,
        )
        assert self.run_cycle.wait_for_server(timeout_sec=10.0), "cycle_node did not start"

    def get_pick_targets_cb(self, request, response):
        response.header.frame_id = "base_link"
        response.targets = [pick_target(part_id, x, y) for part_id, (x, y) in PARTS.items()]
        response.error_code = ErrorCodes.NONE
        return response

    def spin_until(self, done, timeout_s=10.0):
        deadline = time.monotonic() + timeout_s
        while not done() and time.monotonic() < deadline:
            self.executor.spin_once(timeout_sec=0.01)
        return done()

    def start(self):
        """Send run_cycle and return the future of its result."""
        goal = self.run_cycle.send_goal_async(RunCycle.Goal(method="threshold"))
        assert self.spin_until(goal.done), "run_cycle did not answer"
        assert goal.result().accepted, "run_cycle rejected the goal"
        return goal.result().get_result_async()

    def finish(self, result_future, timeout_s=30.0):
        assert self.spin_until(result_future.done, timeout_s), "run_cycle did not finish"
        return result_future.result()  # .status and .result

    def run(self):
        return self.finish(self.start())

    def call_reset(self):
        assert self.reset.wait_for_service(timeout_sec=5.0)
        future = self.reset.call_async(Trigger.Request())
        assert self.spin_until(future.done)
        return future.result()

    def close(self):
        self.cycle.send_signal(signal.SIGINT)
        try:
            self.cycle.wait(timeout=5.0)
        except subprocess.TimeoutExpired:
            self.cycle.kill()
            self.cycle.wait()
        self.log.seek(0)
        print(self.log.read())  # cycle_node's log, shown by pytest when a test fails
        self.executor.shutdown()
        self.tester.destroy_node()
        self.robot_node.destroy_node()


@pytest.fixture
def make_cell():
    rclpy.init()
    cells = []

    def make(grip_results=()):
        cells.append(Cell(grip_results))
        return cells[-1]

    yield make
    for cell in cells:
        cell.close()
    rclpy.shutdown()


def test_successful_cycle(make_cell):
    cell = make_cell()

    outcome = cell.run()

    assert outcome.status == GoalStatus.STATUS_SUCCEEDED, outcome.result.message
    assert outcome.result.error_code == ErrorCodes.NONE
    assert (outcome.result.parts_placed, outcome.result.parts_skipped) == (2, 0)
    assert cell.robot.pose.position == pytest.approx(HOME)  # back home
    assert not cell.robot.gripper_closed  # the last part was released
    assert cell.alarms == []


def test_failed_grip_is_retried_then_skipped_with_an_alarm(make_cell):
    cell = make_cell(grip_results=[False, False, False])  # part 1 is never gripped, part 2 at once
    closes = []  # where the gripper closed, to count the attempts per part
    close_gripper = cell.robot.close_gripper

    def close_and_count():
        closes.append(cell.robot.pose.position[:2])
        return close_gripper()

    cell.robot.close_gripper = close_and_count

    outcome = cell.run()

    assert closes.count(pytest.approx(PARTS[1])) == 3  # the first try and 2 retries
    assert closes.count(pytest.approx(PARTS[2])) == 1
    assert outcome.status == GoalStatus.STATUS_ABORTED  # not every part was placed
    assert outcome.result.error_code == ErrorCodes.GRIP_FAILED
    assert outcome.result.parts_placed == 1
    assert list(outcome.result.skipped_parts) == [1]
    assert cell.spin_until(lambda: cell.alarms), "no alarm raised"
    assert (cell.alarms[0].code, cell.alarms[0].part_id) == (ErrorCodes.GRIP_FAILED, 1)
    assert cell.robot.pose.position == pytest.approx(HOME)


def test_emergency_stop_aborts_the_cycle(make_cell):
    cell = make_cell()
    result_future = cell.start()
    # press it while the robot is on its way to the first part
    assert cell.spin_until(lambda: cell.robot.moving and cell.robot.pose.position != pytest.approx(HOME))
    cell.estop.publish(Bool(data=True))

    outcome = cell.finish(result_future)

    assert outcome.status == GoalStatus.STATUS_ABORTED
    assert outcome.result.error_code == ErrorCodes.EMERGENCY_STOP
    assert outcome.result.parts_placed == 0
    assert cell.spin_until(lambda: cell.alarms), "no alarm raised"
    assert cell.alarms[0].code == ErrorCodes.EMERGENCY_STOP
    stopped_at = cell.robot.pose.position
    cell.spin_until(lambda: False, timeout_s=0.5)
    assert cell.robot.pose.position == stopped_at  # the robot stays where it stopped
    assert stopped_at != pytest.approx(HOME)

    # recovery: released but refused until the reset, then a full cycle
    cell.estop.publish(Bool(data=False))
    assert cell.spin_until(lambda: not cell.robot.estop_active)
    assert cell.run().result.error_code == ErrorCodes.RESET_REQUIRED
    assert cell.call_reset().success
    assert cell.run().status == GoalStatus.STATUS_SUCCEEDED
