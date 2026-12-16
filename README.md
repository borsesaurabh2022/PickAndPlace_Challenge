# Vision-guided pick and place

A camera finds parts on a table and measures the centre and angle of each one. A calibration from four reference
points turns these pixel positions into robot poses, and a pick-and-place cycle moves the parts with a simulated
robot, handling failed grips and an emergency stop. An RViz panel lets you try each step on its own and watch the
cycle run.

Built with ROS 2 Jazzy. No robot or special hardware is needed: a webcam or a saved image is enough.

<!-- images to add: the annotated test photo and an RViz screenshot of the cycle -->


## Installation

**Prerequisites**

- Ubuntu 24.04
- ROS 2 Jazzy, desktop install (includes RViz)

Use a shell without an active Python venv: the nodes run on the system Python, which `cv_bridge` is built for.

**Build**

1. Create a workspace and clone the repository into its `src` folder:

   ```bash
   mkdir -p ~/pickplace_ws/src && cd ~/pickplace_ws/src
   git clone -b ROS2 https://github.com/borsesaurabh2022/Neura_PickAndPlace_Challenge.git
   ```

2. Install the dependencies (the first time on the machine, run `sudo rosdep init && rosdep update` before):

   ```bash
   cd ~/pickplace_ws
   source /opt/ros/jazzy/setup.bash
   rosdep install --from-paths src --ignore-src -y
   ```

3. Build the workspace and source it:

   ```bash
   colcon build --symlink-install
   source install/setup.bash
   ```


## Main design decisions

- **One ROS 2 package per part.** Perception, calibration, robot and cycle are separate nodes that only talk through services, actions and topics from `pickplace_msgs`, so each part runs, is tested and can be replaced on its own.

- **Two detection methods.** `threshold` is based on binary segmentation, `edges` on Canny edge detection; with both, the centre and angle of each part come from its rotated bounding box. The method is chosen per request.

- **Calibration.** An affine transformation from pixels to robot coordinates, fitted to the 4 calibration points by least squares, with a residual check at start: points that do not fit within 1 mm stop the node instead of giving wrong poses.

- **Robot interface.** `robot_node` offers a `move_to` action, `gripper` and `reset` services and `estop` and `robot_state` topics, with a fake robot behind it.

- **Cycle.** A behavior tree (BehaviorTree.CPP) with the grip retries and skipping a part in the tree, and an E-stop guard checked on every tick, so the emergency stop interrupts any step.

- **Error handling.** One central list of error codes for every service, action and alarm; the tree decides per code to retry (failed grip), skip the part, abort with an alarm (emergency stop) or stop the run.

- **Emergency stop.** Latched: after the release, motion stays disabled until a `reset`, and a new run starts at home with a fresh detection.

- **Tests.** No hardware needed: the webcam is faked, and the cycle tests run the real `cycle_node` against the fake robot.

- **Visualization.** An RViz panel with one tab per part to trigger each step and see its result: detections, pick poses as TF frames and the running cycle.


## Solution

Each part is its own ROS 2 package and runs on its own. All commands below run in the workspace (`~/pickplace_ws`)
after `source install/setup.bash`.

### Part 1: Perception

Package `pickplace_perception`, two nodes:

- `camera_node` reads a webcam (a continuous stream) or a saved image from `pickplace_perception/data/` (published
  once).
- `perception_node` detects each part with one of two methods, `threshold` (binary) or `edges` (Canny), gives its
  centre `(u, v)` in pixels and its angle in degrees, and publishes an annotated image. For a saved image it also
  saves result as `pickplace_perception/results/<method>/<name>_annotated.jpg`.

![Perception nodes, topics and service](docs/images/perception_architecture.png)

**Run with a saved image**

```bash
ros2 launch pickplace_perception perception.launch.py source:=image image:=six_objects launch_rviz:=true
```

**Run with a webcam**

```bash
ros2 launch pickplace_perception perception.launch.py source:=webcam device:=/dev/video0 launch_rviz:=true
```

| Argument | Default | Meaning |
|---|---|---|
| `source` | `webcam` | `webcam` or `image` |
| `device` | `/dev/video0` | Webcam device; a link from `/dev/v4l/by-id/` stays the same across reboots |
| `image` | `six_objects` | Sample image (`six_objects`, `four_objects`, `real_objects`) or the path to your own image |
| `method` | `threshold` | `threshold` or `edges` |
| `launch_rviz` | `false` | Opens RViz with the **Perception** tab |

**Results** from `pickplace_perception/results/`: `threshold` misses the two white parts of `six_objects`, `edges`
finds all six. `real_objects` is a webcam photo (640 x 480) of five real parts; both methods find all five.

| Image | `threshold` | `edges` |
|---|---|---|
| <img src="pickplace_perception/data/four_objects.jpg" height="210"> | <img src="pickplace_perception/results/threshold/four_objects_annotated.jpg" height="210"> | <img src="pickplace_perception/results/edges/four_objects_annotated.jpg" height="210"> |
| <img src="pickplace_perception/data/six_objects.jpg" height="210"> | <img src="pickplace_perception/results/threshold/six_objects_annotated.jpg" height="210"> | <img src="pickplace_perception/results/edges/six_objects_annotated.jpg" height="210"> |
| <img src="pickplace_perception/data/real_objects.jpg" height="210"> | <img src="pickplace_perception/results/threshold/real_objects_annotated.jpg" height="210"> | <img src="pickplace_perception/results/edges/real_objects_annotated.jpg" height="210"> |

Without RViz, ask for the parts with:

```bash
ros2 service call /detect_parts pickplace_msgs/srv/DetectParts "{method: edges}"
```

**Errors.** Camera faults (missing webcam, unreadable frame or image file) are logged with their code and retried:
3 attempts 1 s apart, then every 5 s, so the camera recovers by itself. `detect_parts` answers with a code instead
of failing, e.g. `NO_IMAGE` or `NO_PARTS_FOUND`. All codes: [Error codes](#error-codes).

**Tests**

```bash
colcon test --packages-select pickplace_perception --event-handlers console_direct+
```

- `test_detection.py`: centre and angle of the parts in both sample images, with both methods (`threshold` misses
  the two white parts of `six_objects`, `edges` finds all six).
- `test_camera.py`: a live webcam frame, a missing webcam is retried, a failed read reconnects, a saved image is
  published once (webcam faked, no hardware needed).

---

### Part 2: Calibration

Package `pickplace_calibration`, node `calibration_node`:

- Fits an affine transform from pixels to robot coordinates to the 4 calibration points (least squares). For the
  given points: `x = 0.5 v + 100 mm`, `y = 0.5 u - 200 mm`, and the robot yaw is 90° minus the image angle.
- `pixel_to_robot`: one pixel and angle to a pick pose at 20 mm and an approach pose 50 mm above it, as 6D poses in
  `base_link` with the tool pointing down.
- `get_pick_targets`: asks the perception for the parts and returns the pick and approach pose of each one. The
  result is also published on `pick_targets`.

![Calibration nodes, topic and services](docs/images/calibration_architecture.png)

**Run the calibration alone** (no camera needed)

```bash
ros2 launch pickplace_calibration calibration.launch.py
ros2 service call /pixel_to_robot pickplace_msgs/srv/PixelToRobot "{u: 320.0, v: 240.0, angle_deg: 30.0}"
```

**Run with the perception and RViz**

```bash
ros2 launch pickplace_calibration calibration.launch.py source:=image image:=six_objects launch_rviz:=true
```

In the **Calibration** tab choose a method and press **Get pick targets** to fetch the poses of the parts (`edges` finds
all six).

| Argument | Default | Meaning |
|---|---|---|
| `launch_rviz` | `false` | Starts the perception and RViz with the **Calibration** tab |
| `source`, `device`, `image`, `method` | as in Perception | Passed to the perception, with `launch_rviz` only |
| `config` | `config/calibration.yaml` | Calibration points, pick height (20 mm) and approach offset (50 mm) |

![Calibration in RViz](docs/images/calibration_rviz.png)

Without RViz, with the perception running:

```bash
ros2 service call /get_pick_targets pickplace_msgs/srv/GetPickTargets "{method: edges}"
```

**Errors.** Calibration points that do not fit (e.g. a typo) stop the node at start, so it never gives wrong poses
(`CALIBRATION_INVALID`). A part outside the calibration points still gets a pose, flagged as extrapolated (a warning
only). Errors of the perception are passed through. All codes: [Error codes](#error-codes).

**Tests**

```bash
colcon test --packages-select pickplace_calibration --event-handlers console_direct+
```

- `test_calibration.py`: pixel to robot on the 4 calibration points and the image centre, and the pick and approach
  poses (the unit tests the assignment asks for).

---

### Part 3: Pick and place cycle

Packages `pickplace_robot` and `pickplace_cycle`:

- `robot_node`: the robot interface (moves, gripper, inputs, emergency stop) with a fake robot behind it.
- `cycle_node`: the cycle as a behavior tree, started with `run_cycle`. Per part: wait for the part (3 s timeout),
  approach, descend, grip and check, place, release, home.
- Failed grip: retried twice, then the part is skipped with alarm 502.
- Emergency stop: aborts the run at any step with alarm 401; motion needs a `reset` afterwards.

![Cycle nodes, topics, services and actions](docs/images/cycle_architecture.png)

**Behavior tree**

The cycle is executed by a behavior tree (BehaviorTree.CPP, `behavior_trees/pick_and_place.xml`), which `cycle_node`
ticks 50 times a second. Its leaves are plugins of this package:

- Action nodes do a step through the other nodes: `MoveTo` (action `move_to`), `Gripper` (service `gripper`),
  `GetPickTargets`, `WaitForPart`, `TargetPoses` and `RaiseAlarm`.
- Condition nodes check a state and return success or failure: `EStopReleased` (from `robot_state`), `HoldsPart`
  (the gripper's feedback) and `LastErrorIs` (the error code of the failed step).

Sequences, fallbacks, a retry and a loop from BehaviorTree.CPP connect them into the cycle.

**1. The cycle**: the E-stop guard is checked again on every tick, so it stops any running step; if the guarded cycle
fails on an emergency stop, the emergency stop branch raises the alarm.

![Behavior tree of the cycle](docs/images/behavior_tree_cycle.png)

**2. Pick and place one part** (`PickAndPlacePart` above): up to 3 grip attempts, each checked with `HoldsPart`, then
the part is placed, or skipped with an alarm if it was not gripped.

![Behavior tree of picking and placing one part](docs/images/behavior_tree_pick_and_place_part.png)

**Run with RViz**

```bash
ros2 launch pickplace_cycle cell.launch.py source:=image image:=six_objects launch_rviz:=true
```

In the **Cycle** tab choose `edges` (to pick all six parts) and press **Run cycle**. Try the failure cases with
**Fail next grips**, **EMERGENCY STOP** and **Reset**, and **Part present**.

| Argument | Default | Meaning |
|---|---|---|
| `source`, `device`, `image`, `method` | as in Perception | Camera and detection |
| `grip_results` | empty | Scripted grip results at start, e.g. `"[false, false, false]"`; empty: every grip succeeds |
| `cell_config` | `config/cell.yaml` | Home and place poses, part timeout, Groot2 port |
| `launch_rviz` | `false` | Opens RViz with the panel in the **Cycle** tab |

![Cycle in RViz](docs/images/cycle_rviz.png)

**Run without RViz**

```bash
ros2 launch pickplace_cycle cell.launch.py source:=image image:=six_objects
ros2 action send_goal --feedback /run_cycle pickplace_msgs/action/RunCycle "{method: edges}"
```

```bash
ros2 param set /robot_node grip_results "[false, false, false]"   # the next 3 grips fail
ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"      # press the emergency stop
ros2 topic pub --once /estop std_msgs/msg/Bool "{data: false}"     # release it
ros2 service call /reset std_srvs/srv/Trigger                      # enable motion again
ros2 param set /robot_node part_present false                      # no part: the wait times out
ros2 topic echo /alarm                                             # alarms of the cycle
```

The tree can be watched live in Groot2 (port 1667); its free version only monitors trees of up to 20 nodes, this
one has 41.

**Errors.** Every step of the tree reports a code. A failed grip is retried and then skipped with an alarm, an
emergency stop aborts the run with an alarm, and any other error (part timeout, unreachable pose, missing server)
stops the run with its code in the result. All codes: [Error codes](#error-codes).

**Tests**

```bash
colcon test --packages-select pickplace_cycle --event-handlers console_direct+
```

- `test_cycle.py` runs the real `cycle_node` against the fake robot, without hardware, and covers the three cases
  the assignment asks for: a successful cycle; a failed grip (3 attempts, part skipped, alarm 502, run ABORTED);
  an emergency stop (pressed during the approach: run ABORTED with 401, alarm, the robot stops; after the release
  `RESET_REQUIRED` until reset, then the next run succeeds).


## Part 4: Written questions

**1. Define edge cases and error handling methods that you would like to integrate and how?**

Already handled: a missing camera or unreadable frame (retried, then reported), no parts or invalid input (a coded
answer instead of a crash), poses out of reach or outside the calibrated area, a part that never arrives
(timeout), a failed grip (retried, then skipped with an alarm) and an emergency stop at any step. I would add a
check that the part is still held during transport and that the place position is free before releasing, and a
watchdog that stops the cycle when `robot_state` stops arriving. Each would be a condition node in the behavior tree
with its own error code, so the tree decides per code whether to retry, skip or stop, and every alarm and run result
would be logged for later analysis.

**2. A robot consistently picks 2 mm away from the target. Where do you look first?**

A consistent offset is a systematic error, so I would look at the calibration first: whether the camera or the table
moved since it was taken, and how well the calibration points fit (this solution checks their residual at start).
Next the tool and the frames: a wrong TCP offset, gripper finger geometry or base frame shifts every pick by the same
amount, and so does the part height, since the camera sees the top of the part while the calibration is for the
table plane. To tell these apart I would put a marker at a known position and compare its detected pixel, the
converted robot pose and the pose the robot actually reaches.

**3. What should the software do when an emergency stop is released?**

Nothing should move on the release alone: the stop stays latched until an operator confirms it with a reset (here
the `reset` service; until then every move is refused with `RESET_REQUIRED`). After the reset the software should
first check the state: where the robot is and whether the gripper still holds a part. A new run should start only on
an explicit command, from a safe position (home) and with a fresh detection, because parts may have been moved while
the cell was stopped.


## Known limitations

- Detection: `threshold` misses white parts on white paper (`six_objects`: 4 of 6 found, `edges` finds all 6). Both
  methods are tuned for contrasting parts on plain white paper; other light or backgrounds may need the parameters
  in `pickplace_perception/config/perception.yaml`.
- Real parts: a tall part away from the image centre shows a side wall, which `edges` can include in the box (in a
  live test the centre moved by about 12 px). Hard shadows and parts smaller than about 40 x 40 px (camera too high)
  are not found reliably; diffuse light from above and a camera close above the table help.
- Calibration: a 2D affine map from 4 points, for a camera looking straight down. Lens distortion and the part
  height (the camera sees the top of the part, the calibration is for the table plane) are not corrected.
- Every part is picked at the same height (20 mm); the detection gives no part size or height.
- The fake robot has no arm model, kinematics or collision check: the tool moves along straight lines, and the reach
  is only checked as a distance from the base.
- All parts are placed at the same place position.
- One run picks the parts of one detection. After an emergency stop a new run detects again: a saved image then
  shows all parts again, also those already placed; a live camera sees only the remaining ones.


## Error codes

Every service, action and alarm reports one code of `pickplace_msgs/msg/ErrorCodes.msg`, and the logs show it as
`[NAME] : message`. A code from an earlier step is passed on unchanged, e.g. a perception error ends a cycle run
with that code.

| Code | Name | Raised by | Meaning and reaction |
|---|---|---|---|
| 101 | `WEBCAM_MISSING` | camera_node | Webcam not connected, in use or not permitted; retried |
| 102 | `WEBCAM_READ_FAILED` | camera_node | The webcam gave no frame; reopened and retried |
| 103 | `CAMERA_UNAVAILABLE` | camera_node | Still no frame after 3 attempts 1 s apart; retried every 5 s |
| 104 | `IMAGE_MISSING` | camera_node | Image file not found; retried |
| 105 | `IMAGE_UNREADABLE` | camera_node | Image file cannot be read; retried |
| 201 | `NO_IMAGE` | perception_node | No frame yet, or the webcam frame is older than 2 s |
| 202 | `INVALID_IMAGE` | perception_node, calibration_node | The frame cannot be converted, or the image is not 4:3 |
| 203 | `INVALID_METHOD` | perception_node | Method is neither `threshold` nor `edges` |
| 204 | `NO_PARTS_FOUND` | perception_node | No part in the image |
| 301 | `CALIBRATION_INVALID` | calibration_node | Points do not fit an affine transform (off by more than 1 mm, or on one line); the node stops at start |
| 302 | `OUTSIDE_CALIBRATED_AREA` | calibration_node | Warning only: the pose is extrapolated and flagged |
| 303 | `PERCEPTION_UNAVAILABLE` | calibration_node | No perception, or no answer within 5 s |
| 401 | `EMERGENCY_STOP` | robot_node, cycle_node | Emergency stop pressed: motion stops, the run aborts with an alarm |
| 402 | `POSE_UNREACHABLE` | robot_node | Pose below the table or out of reach (0.12 to 0.45 m from the base); move refused |
| 403 | `RESET_REQUIRED` | robot_node, cycle_node | Emergency stop released; motion disabled until `reset` |
| 501 | `PART_TIMEOUT` | cycle_node | No part present within 3 s; the run stops |
| 502 | `GRIP_FAILED` | cycle_node | No part held after 3 grip attempts: part skipped, alarm, the run ends ABORTED |
| 503 | `SERVER_UNAVAILABLE` | cycle_node | A service or action the cycle needs is not running; the run stops |
| 504 | `GOAL_REJECTED` | cycle_node | The robot refused a move, e.g. while still moving; the run stops |


## To do

- [x] Perception: save the annotated image to a file (`pickplace_perception/results/`).
- [x] Write a section on the main design decisions.
- [ ] Way forward: what I would do next.
- [ ] Real test photo and its annotated result.
- [ ] Test with a webcam and real objects.
- [ ] Rewrite Part 4 in my own words.
- [ ] Update the README for the design decisions, the way forward, the test photo and Part 4.
- [ ] Push the commits and create the merge request.
- [ ] Check with a fresh clone before sending.
