# AGENTS.md

Guide for developers and AI agents working in parallel on `ros2_rover_contest`.

## 1. Purpose and architecture

The repository is split into two independent stacks. When changing one, don't break the other:

- **Gazebo simulator (`use_sim_time:=true`)** — must keep working with default parameters:
  - `src/rover_contest/launch/race.launch.py`, `launch/simulation.launch.py`
  - `src/rover_contest/rover_contest/race_node.py`
  - `src/rover_contest/rover_contest/mission.py`
  - `src/rover_contest/rover_contest/track.py`
  - `src/rover_contest/rover_contest/perception.py`
  - `src/rover_contest/config/track.yaml`
  - `tools/trial.py`, `tools/trial.sh`, `tools/sim-env.bash`, `tools/fetch-simulator.sh`
- **Real robot (`Orange Pi` + `Pixhawk` + `USB camera` + `SLLIDAR C1`)**:
  - `src/rover_contest/launch/lane.launch.py` — lane following (camera + lidar + MAVLink bridge)
  - `src/rover_contest/launch/checkpoints.launch.py` — `lane.launch.py` with the checkpoint scenario enabled (`checkpoints: true`)
  - `src/rover_contest/launch/real.launch.py` — runs `race_node` on the real robot (`allow_real_time: true`)
  - `src/rover_contest/rover_contest/mavlink_bridge.py` — our own MAVLink v2 ↔ ROS 2 bridge with no external dependencies
  - `src/rover_contest/rover_contest/lane_follower.py` — tape detector, PID, stop in the yellow zone, optional `CheckpointCourse` launch
  - `src/rover_contest/rover_contest/line_guard.py` — last word on steering: keeps the predicted way of the wheels off the lines
  - `src/rover_contest/rover_contest/brake_zone.py`, `stopping.py` — stop in the braking zone; stop at a chosen place
  - `src/rover_contest/rover_contest/block_gap.py` — driving through the gap beside a block (lane from the camera minus block from the lidar), no ROS inside
  - `src/rover_contest/rover_contest/marks.py`, `gate.py` — camera marks (stop line, gate flag, finish squares); stop, wait and go at the gate, cross the finish
  - `src/rover_contest/rover_contest/bays.py`, `parking.py` — finds the two bays (camera) and the free one (lidar); drives in on an arc, stands, backs out
  - `src/rover_contest/test/track_sim.py` — closed-loop simulator for tests: the real `lane_follower` node with a drawn camera picture and lidar on the track map (`test/data/track_map.png`), no ROS or Gazebo needed
  - `src/rover_contest/rover_contest/checkpoint_course.py` — checkpoint state machine (green traffic light → braking zone → 3 blocks → blue parking → barrier → finish). A missed station is logged and skipped; it must never stop the robot
  - `src/rover_contest/rover_contest/traffic_light.py` — finds the green lamp in the frame to start `CheckpointCourse`
  - `src/rover_contest/config/settings.yaml` — **all tuning values of the real robot**: speeds, steering, motor control, blocks, traffic light, stations. Both nodes read it; do not add numbers to the code or defaults to the launch files
  - `src/rover_contest/rover_contest/geometry.py` — measured facts (robot size, lane width, camera position)
  - `lane_thresholds.yaml` — detector thresholds calibrated for the real track
  - `tools/tune_lane.py`, `tools/auto_tune_lane.py`, `tools/live_view.py`, `tools/save_frames.py` — threshold tuning, camera/lidar viewing, and frame saving
  - `tools/live_page.py` — web side of `live_view.py` (newest picture only, shows its age, no ROS inside); `tools/view_check.py` — measures view and driving before/after a change
  - `tools/record_run.py`, `tools/run_archive.py` — one folder per driving attempt in `~/runs` (telemetry, lidar, pictures, logs, settings used); download it as one zip from `http://<robot>:8080/runs`
  - `datasets/hand_walk/` — a recorded full lap of the real track (`hand_walk.mp4`, `hand_walk.tgz`)

**What changed, why, and how to switch it off or revert it: `docs/changelog.md`.** Read it before changing driving code.

Detailed documentation: `docs/real-robot.md`, `docs/lane-tuning.md`, `docs/simulation.md`, `docs/architecture.md`, `docs/results.md`.

## 2. Parallel work and Git rules

- **Before starting any task**, sync and check for recent commits from teammates:
  ```bash
  git fetch --all --prune
  git status --short
  git log --all --oneline --decorate -n 15
  ```
- **Branches**:
  - the working branch for the real robot is `real-robot-support`;
  - do not push directly to `main` without agreeing on it first;
  - do large or experimental tasks in a separate branch.
- **Before `git push`**, run `git pull --rebase origin real-robot-support` (or `merge` if needed) and re-run the tests.
- **Shared files with a high risk of conflicts**:
  - `src/rover_contest/rover_contest/lane_follower.py`
  - `src/rover_contest/launch/lane.launch.py`
  - `lane_thresholds.yaml`
  - `docs/real-robot.md`
  Do not overwrite them wholesale or revert other people's changes — make targeted edits and coordinate the parameter/topic interface.
- **Isolating new features**: put new stages and modes in separate modules with an enable flag and safe defaults (following the pattern of `checkpoint_course.py` and `checkpoints: true` in `checkpoints.launch.py`), so that the base `lane.launch.py` and `race.launch.py` keep working as before.
- **Changelog**: every commit that changes how the robot drives, a setting or a tool gets an entry in `docs/changelog.md` with its hash, reason, settings, files and how it was checked (simulator, recordings or track). The rules are at the end of that file.
- **Commits**: do not commit build artifacts and caches (`build/`, `install/`, `log/`, `runs/`, `__pycache__/`, `.pytest_cache/`) or temporary files.

## 3. Hardware and safety invariants (`Orange Pi` + `Pixhawk`)

- **Pixhawk**:
  - do not reflash the Pixhawk or change its parameters without an explicit request from the user;
  - transport is MAVLink v2 over UART `/dev/ttyS3 @ 57600`;
  - control in `Guided` mode (`15`) works through `SET_ATTITUDE_TARGET` (`msgid=82`, `type_mask=0x83`: `body_yaw_rate` and `thrust`), while `SET_POSITION_TARGET_LOCAL_NED` is ignored;
  - `mavlink_bridge` expects `/cmd_vel` to be published continuously (including `(0.0, 0.0)` when holding/stopped, `stop_on_zero=False`, `cmd_timeout_s=0.50` with a fallback to `Hold=4` when commands are lost).
- **Actuator safety**:
  - never enable `/robocar/enable_control {data: true}` without explicit confirmation from the user;
  - readiness check: `/robocar/set_guided` → `/robocar/check_ready`;
  - quick stop: `/robocar/set_hold` (or `/robocar/enable_control {data: false}`).
- **Lidar (`SLLIDAR C1`, `/dev/ttyS0 @ 460800`, `frame_id:=laser_frame`)**:
  - mounted at the rear of the chassis (`x = -0.130 m` in `base_link`, ~`0.23 m` to the front bumper);
  - for the real robot, use `is_stop_blocked()` in `lane_follower.py` (currently `stop_dist_m=0.24`, `stop_half_width_m=0.125`), not the simulator's `perception.blocked()` (its margin is too small for the real stopping distance and latency).
- **`/odom` odometry from the Pixhawk**:
  - the current build has no GPS and the wheel encoders are disabled (`WRC_ENABLE=0`), so `LOCAL_POSITION_NED` drifts noticeably in position and heading even at rest;
  - when working with `checkpoint_course.py` and `config/settings.yaml`, account for this drift and always verify search intervals and distances on the real track (do not rely on `/odom` for blind lane following).
- **Camera and track**:
  - resolution is `640×480` (`v4l2_camera_node` on `/dev/video0`); the lane width model `width(y) = 7.131 * (y - 245.4)` was fitted on `hand_walk` — if the camera angle/height changes, it must be recomputed (`tools/auto_tune_lane.py`);
  - the real track has a turquoise-green acceleration/braking zone, horizontal yellow braking stripes, brown bumps (which fall into the yellow mask), and strong glare from the ceiling lights;
  - the one-time stop in the yellow zone (`detect_brake_zone`) must be tied to `enabled == True` from `/mavlink/status`, and when waiting for the traffic light, to leaving `wait_green`, so that it isn't used up before the start.

## 4. Checks before committing

Run all commands from the root of `ros2_rover_contest`. **Keep the existing `PYTHONPATH`** when running `pytest` (otherwise ROS packages such as `geometry_msgs` won't be found).

- Locally (e.g. ROS 2 Jazzy):
  ```bash
  source /opt/ros/jazzy/setup.bash
  python3 -m py_compile \
    src/rover_contest/rover_contest/*.py \
    src/rover_contest/launch/*.py \
    tools/tune_lane.py tools/auto_tune_lane.py tools/live_view.py
  PYTHONPATH="src/rover_contest:$PYTHONPATH" pytest -v src/rover_contest/test
  ```
- On the robot (ROS 2 Lyrical, ROS domain 69, set in `tools/robot-env.bash`):
  ```bash
  source tools/robot-env.bash
  colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF
  PYTHONPATH="src/rover_contest:$PYTHONPATH" pytest -v src/rover_contest/test
  ```
- If you change `LaneDetector`, the thresholds, or `lane_thresholds.yaml`, always check the result offline on `datasets/hand_walk/` (from `hand_walk.tgz` / `hand_walk.mp4`).

## 5. Working with the robot (`ssh Orange`)

- Do not connect to `Orange` if the user hasn't asked you to, or has explicitly said that the robot is currently unavailable/far away.
- To run processes in the background over SSH, use `setsid -f ... >/tmp/<name>.log 2>&1 </dev/null` so the session doesn't hang.
- Avoid `pkill -f` with a pattern that appears in the SSH command line itself (otherwise `pkill` will kill its own `bash -c` session). Use `killall -9 <exec>` or select PIDs via `ps ... | awk ...`.
