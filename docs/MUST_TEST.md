# MUST TEST

Critical things to try as soon as we have the track. Race and defence: **2026-12-28**. Written 2026-12-26.

**Rules:** change one thing at a time, in the order below. If a test fails, revert that thing and go on.
Write the run's name (`run_...`) and the result into the table.

| # | What | State | Go back to | Result |
|---|---|---|---|---|
| 1 | Known working version still drives a full lap | drove on 26.12 | `6f2ce5a` | |
| 2 | Finish line is recognised | **missed in the last run** | nothing changed yet, `6f2ce5a` | |
| 3 | New live view does not disturb driving | not tried on the robot | `6f2ce5a` | |
| 4 | Bigger picture buffer | **not built yet**, only proven on the Mac | `6f2ce5a` (default buffer) | |
| 5 | Engine sound during a lap | no lap result noted yet | do not start it | |
| 6 | Video encoder on the Orange Pi | measured only on the Mac | `hud_video_levels` lower | |
| 7 | Power-on, carry it around, Zero, Start, Stop | worked with a fake robot | `hud/deploy/on_robot.sh uninstall` | |
| 8 | Full lap with phone program and video, compared with test 1 | not tried on the robot | uninstall | |
| 9 | Full lap with sound and about 5 viewers | not tried on the robot | `systemctl --user disable --now robocar-sound` | |
| 10 | Driving with the sliders | drove on 27.12; turning on the spot starts 2-4 s late | do not use it | |
| 11 | **Pixhawk speed after carrying the robot** | **reported -235 m/s once, trigger unknown** | full power off and on | |

Tests 6 to 10 are the branch `features/hud_improvements` (`hud/README.md`). **Stop changing things 1.5 h before the race**
and drive one more full lap with exactly the setup for the race. Whatever is not solid by then is uninstalled.

## The known working version: `6f2ce5a`

- `run_20261226_140047`: full lap, 119.9 s from green to finish, no missed stations (from the commit message).
- `run_20261226_162113`: full lap without a cable, same code. Lights, braking, 3 blocks, parking and gate worked;
  the finish line was missed (test 2).

During the second run the robot's Git said `f9c3923` plus 13 edited files. Together they are exactly `6f2ce5a`.

**Go back to it completely.** On the robot, in `~/ros2_rover_contest`, motors off:

```bash
tools/start_robot.sh --stop
```
```bash
git status --short
```

If that lists edited files, stop and save them first. If it lists nothing:

```bash
git switch --detach 6f2ce5a && tools/start_robot.sh --race
```

"Unknown commit" means the robot has not received it yet: bring it from the Mac with `robot_update/viewer.bundle`.

## 1. The known working version still drives

- **Why:** battery, light, camera angle and track change from day to day. Without this lap we cannot tell whether a
  later failure comes from our change.
- **Test:** one full `--race` lap on `6f2ce5a`.
- **Pass:** all stations done, no line touched. Keep the recording as the comparison for the other tests.

## 2. Finish line

- **What is going on:** in `run_20261226_162113` another team's robot stood just before the finish. Ours correctly
  waited behind it for about 77 s. When the way was free, it drove on but never recognised the finish squares
  (`finish_squares_missed`). It stopped only because of the backup rule, 3.4 m after the gate, in the green zone.
- **Why it matters:** the backup relies on wheel distance, which is not exact. The cause of the miss is not known: the
  other robot, or lost pictures (test 4).
- **Test:** a lap with a free finish, then one where something blocks the way just before the finish and is removed.
- **Pass:** `lane.log` of the run says `finish -> done` **without** `finish_squares_missed`.
- **If it fails:** send the recording for analysis. Settings: `finish_squares`, `finish_pictures`, `finish_distance_m`.

## 3. New live view (`38724b3`)

- **What is going on:** the page on port 8080 now shows the newest camera picture instead of the one with the lines.
  `lane_follower` is unchanged, but the page now reads the camera topic while somebody watches.
- **Why it matters:** an extra reader could take pictures away from the driving code. In the container it did not.
- **Test:** the steps in "Compare on the robot" below.
- **Pass:** "camera age in lane_follower" and `/cmd_vel` are no worse after the update than before, and no worse with
  somebody watching than with nobody.
- **If it fails:** do not open the page during a run, or bring back the old page (last command below).

### Compare on the robot

Run these from the Mac terminal, over the cable, with the motors off and all live view tabs closed.

1. Copy the files:

   ```bash
   cd "/Users/danielgehrman/Documents/Programming/Uni/робототехника РОБОТ/robot_update" && scp -o BindInterface=en8 viewer.bundle view_check.py orangepi@169.254.250.1:
   ```

2. Measure **before**:

   ```bash
   ssh -B en8 orangepi@169.254.250.1 'cd ~/ros2_rover_contest && tools/start_robot.sh --practice && source tools/robot-env.bash && python3 ~/view_check.py'
   ```

3. Check the robot's 13 edited files. **If this lists any files, stop and send the output to Claude:**

   ```bash
   ssh -B en8 orangepi@169.254.250.1 'cd ~/ros2_rover_contest && git diff > ~/robot_edits.patch && git fetch ~/viewer.bundle real-robot-support:viewer-fix && git diff --stat 6f2ce5a && echo CHECKED'
   ```

4. Update. This does nothing if the files differ from GitHub's version:

   ```bash
   ssh -B en8 orangepi@169.254.250.1 'cd ~/ros2_rover_contest && git diff --quiet 6f2ce5a && git reset -q 6f2ce5a && git merge --ff-only viewer-fix && git log --oneline -1'
   ```

5. Measure **after**:

   ```bash
   ssh -B en8 orangepi@169.254.250.1 'cd ~/ros2_rover_contest && tools/start_robot.sh --practice && source tools/robot-env.bash && python3 tools/view_check.py'
   ```

Send both measurements to Claude. To go back to the old page:

```bash
ssh -B en8 orangepi@169.254.250.1 'cd ~/ros2_rover_contest && git checkout 6f2ce5a -- tools/live_view.py tools/start_robot.sh && tools/start_robot.sh --practice'
```

## 4. Bigger picture buffer

- **What is going on:** ROS passes pictures between programs through a 512 KB piece of memory. One camera picture is
  614 KB, so many get lost. In the container the driving code received 9-16 of 30 pictures per second, and all 30 with
  a 16 MB buffer. **Not confirmed on the robot.** The setting still has to be added, as a switch that is off by default.
- **Why it matters:** in the last run the driving code's newest picture was usually fresh, but 5% of the time older than
  0.34 s, and once 1.15 s. That worst case was while driving to the finish, about 1.3 s before it stopped behind the
  other robot.
- **What could go wrong:** (a) more pictures are more work for the processor. The Orange Pi can probably handle it, but
  nobody has measured it. (b) Settings that count pictures (`green_frames`, `brake_confirm_frames`,
  `gate_open_frames`, `finish_pictures`) are reached sooner, so the robot reacts a little earlier.
- **Test A, motors off:** run `view_check.py` as in test 3 with the small and then the big buffer, and watch `top`.
  **Pass:** the camera age drops, `/cmd_vel` is not slower, the processor is not full.
- **Test B, only after A:** a practice lap, then a race lap. Watch the green light, braking zone, gate and finish.
  **Pass:** at least as good as the lap from test 1.
- **If it fails, or there is no time for both laps:** race with the default buffer.

## 5. Engine sound (`dynamic_rev/`)

- **What is going on:** a separate program, outside this repo, that turns `/cmd_vel` into sound. It only listens.
- **Why it matters:** it calculates sound all the time on the same processor that drives. It also puts a speaker and
  a cable on the robot, which can block the lidar or change the balance.
- **Test:** a lap with the speaker mounted and the sound on. During it, unplug the audio cable once.
- **Pass:** driving matches test 1, also after unplugging, and the camera age in `/lane/status` is no worse.
- **If it fails:** do not start it and take the speaker off. It has no commit because the folder is not in Git.

## 11. Pixhawk speed after carrying the robot

- **What is going on:** on 27.12 the Pixhawk reported up to -235 m/s and tens of kilometres while the robot stood still.
  The commands were 0, but the robot drove forward by itself. Switching the power off completely and on again fixed it.
  Carrying the robot may be the trigger; that is a guess.
- **Why it matters:** the race code uses the same speed and distance, so this ruins a graded run. Nothing warns about it,
  and Zero does not help: it does not reset the Pixhawk.
- **Test:** put the robot down, switch it on and leave it alone for a minute. Then watch the speed, on the robot:

  ```bash
  cd ~/ros2_rover_contest && source tools/robot-env.bash && ros2 topic echo /odom --field twist.twist.linear.x
  ```

  1. Let it stand for 2 minutes. Write down the speed.
  2. Pick it up, carry and turn it for 30 seconds, put it down.
  3. Let it stand for 30 seconds. Write down the speed again.
- **Pass:** within about 0.05 m/s of 0 after steps 1 and 3.
- **If it fails:** after carrying, always switch the power off for 10 seconds, on again at the start line, and wait a
  minute without touching it. Tell Claude after which step it failed.
- **Before every start, whatever the result:** look at the speed once. Not near 0 means power off and on.

## Before the race

- [ ] Decide on one version, write its hash here: `________`
- [ ] A full `--race` lap on exactly that version, with the same battery, speaker and cables as in the race
- [ ] No changes after that lap
- [ ] At the start line: the reported speed is near 0 (test 11)
