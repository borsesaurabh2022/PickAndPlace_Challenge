"""Part 3 on its own: run the pick-and-place cycle for every part of Part 2's poses.json.

There is no real robot, so the cycle runs on the FakeRobot. Its script can be set from the
command line to try the failure cases:

    python -m pickplace.cycle                        # results/poses.json, everything works
    python -m pickplace.cycle --fail-grips 3         # first part: 3 failed grips -> skipped + alarm
    python -m pickplace.cycle --estop-at 15          # E-stop at the 15th robot command
    python -m pickplace.cycle --no-part              # the part never arrives -> timeout
"""

import argparse
import logging
import sys

from pickplace.calibration.poses import read_pick_targets
from pickplace.cycle.pick_place import DEFAULT_CELL_FILE, CellConfig, CycleStatus, PickPlaceCycle
from pickplace.errors import PickPlaceError
from pickplace.robot.fake_robot import FakeRobot

log = logging.getLogger("pickplace.cycle")

# after these the job cannot go on: no part arrives, the E-stop locked the cycle, or the robot refused
STOPS_THE_JOB = (CycleStatus.TIMEOUT, CycleStatus.ABORTED, CycleStatus.FAULT)


def main(argv=None) -> int:
    args = _parse_args(argv)
    logging.basicConfig(level=logging.DEBUG if args.verbose else logging.INFO,
                        format="%(levelname)-7s %(message)s")
    try:
        return _run(args)
    except PickPlaceError as error:
        log.error("%s", error)
        return 1


def _run(args) -> int:
    cell = CellConfig.from_file(args.cell)
    targets, info = read_pick_targets(args.poses)
    log.info("%d part(s) from %s (%s)", len(targets), args.poses,
             "live camera" if info.get("is_live") else "stored image")

    robot = FakeRobot(grip_results=[False] * args.fail_grips,
                      part_arrives_after=None if args.no_part else 0,
                      estop_at_command=args.estop_at)
    cycle = PickPlaceCycle(robot, cell)

    results = []
    for target in targets:
        result = cycle.run(target)
        results.append(result)
        if result.status in STOPS_THE_JOB:
            log.error("Job stopped after part %d (%s)", target.part_id, result.status.value)
            break

    _print_table(targets, results)
    done = len(results) == len(targets)
    return 0 if done and all(r.status not in STOPS_THE_JOB for r in results) else 1


def _parse_args(argv):
    parser = argparse.ArgumentParser(
        prog="python -m pickplace.cycle",
        description="Pick and place every part of a poses.json file, on the FakeRobot.",
    )
    parser.add_argument("poses", nargs="?", default="results/poses.json",
                        help="Part 2 output (default: results/poses.json)")
    parser.add_argument("--cell", default=DEFAULT_CELL_FILE,
                        help="cell config (default: config/cell.yaml)")
    parser.add_argument("--fail-grips", type=int, default=0, metavar="N",
                        help="let the first N grip attempts fail")
    parser.add_argument("--estop-at", type=int, metavar="N",
                        help="press the E-stop at the N-th robot command")
    parser.add_argument("--no-part", action="store_true",
                        help="the part_present input never turns on")
    parser.add_argument("-v", "--verbose", action="store_true", help="show debug messages")
    return parser.parse_args(argv)


def _print_table(targets, results):
    print()
    print(f"{'part':>4}  {'status':<8}  {'grip attempts':>13}  note")
    for i, target in enumerate(targets):
        if i < len(results):
            r = results[i]
            print(f"{r.part_id:>4}  {r.status.value:<8}  {r.grip_attempts:>13}  {r.message}")
        else:
            print(f"{target.part_id:>4}  {'not run':<8}  {'':>13}")
    print()


if __name__ == "__main__":
    sys.exit(main())
