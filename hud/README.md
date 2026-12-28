# Robot live view, phone control and sound

```text
remote.py (robot) -- telemetry, video --> relay.py (VPS) --> everybody: video, telemetry
                  <-- commands ---------                <-- everybody: soundboard
sound.py (robot)                                        <-- the owner: Zero, Start, Stop, driving, volumes
```

The robot opens all connections itself. The relay passes on only a fixed list of commands, and all of them except
the soundboard need the owner's cookie. If phone, internet, relay or `remote.py` fail during a run, the run goes on.

| File | What it does |
| --- | --- |
| `relay.py` | Server: login, passes messages from one robot to all browsers |
| `sender.py` | Keeps the newest value of each topic and sends it 5 times a second |
| `replay.py` | Plays a recorded run through the same sender |
| `remote.py` | Robot: phone control, video and telemetry. Starts at power-on |
| `control.py` | What the phone may do and when. **The relay needs this file too** |
| `video.py` | Robot: H.264 video through ffmpeg, picks the quality that the network can carry |
| `sound.py`, `mixer.py` | Robot: engine, songs, driver and soundboard on the AUX jack. Starts at power-on |
| `robot_node.py` | The older one-way version, started by `start_robot.sh`. Steps aside when `remote.py` runs |
| `video_test.py` | Compares video settings on recorded pictures, also on simulated bad networks |
| `wsclient.py` | Small WebSocket client, standard library only |
| `make_config.py` | Creates config files with random secrets |
| `static/` | The pages: `/` for everybody and `/drive` for the owner share `app.js`; `/util` has all numbers; `keys/` are the soundboard pictures |
| `static/presentation/` | The slides at `/presentation`, for everybody with the passcode. Clips, pictures and fonts are in `contents/` |
| `tests/` | `python -m pytest tests` |
| `tests/fake_robot/` | The real robot programs with pretend hardware in the `ros2` container: `run.sh`, then `check.py` |
| `deploy/` | Services and install script for the robot, nginx and service for the VPS |

## Replay on the Mac

Terminal 1, the relay:

```bash
cd "/Users/danielgehrman/Documents/Programming/Uni/робототехника РОБОТ/repo/hud"
/Volumes/SSD/Programming/ROS/venvs/autorace/bin/python relay.py
```

Terminal 2, the recording:

```bash
cd "/Users/danielgehrman/Documents/Programming/Uni/робототехника РОБОТ/repo/hud"
/Volumes/SSD/Programming/ROS/venvs/autorace/bin/python replay.py
```

Open <http://127.0.0.1:8088>. The passcode is `viewer_passcode` in `config.local.json`
(if that file is missing, run `make_config.py` first). `Ctrl+C` stops each one.
`replay.py --from 40` skips ahead, `--loop` repeats, `--speed 5` is for quick tests only.

## Local mode: track without internet

The robot, Mac and phone must be on the same trusted Wi-Fi. This is plain http: anyone on that Wi-Fi could
read the passcode and the pictures.

1. Mac: `/Volumes/SSD/Programming/ROS/venvs/autorace/bin/python relay.py --host 0.0.0.0`.
   If macOS asks whether Python may accept connections, that is this server.
2. Look up the Mac's address yourself: System Settings > Wi-Fi > Details > IP address.
3. Phone: `http://MAC_ADDRESS:8088`.
4. Robot: a `config.robot.json` with `robot_token` from `config.local.json` and
   `"relay_url": "ws://MAC_ADDRESS:8088/robot"`; start the node with `--allow-plain-ws`.

`tools/live_view.py` on port 8080 stays the fallback.

## Power-on and phone control

**Power-on:** lidar, camera, bridge and race code start with the motors off. Carrying the robot around does nothing.

| Button | What happens |
| --- | --- |
| Zero | Position and course go back to the start. Optional, Start works without it. Put the robot down first |
| Start run | The race begins, by default at the green light. The robot's own switch and Safety button must be on |
| Stop | Motors off, always and at once |
| Drive | The race code is stopped, the two sliders drive. End drive starts the race code again (about 5 s) |
| Green light | Wait for it (race) or ignore it (practice) |

- Without slider data for 0.4 s the robot stands still. After 60 s it goes back to the race code.
- After a restart of `remote.py` during a run the page shows the run again. It is never stopped or restarted by that.

**Install on the robot** (code in `~/ros2_rover_contest`, key in `~/hud/config.robot.json`, `dynamic_rev` in `~/dynamic_rev`):

```bash
sudo apt install ffmpeg
~/ros2_rover_contest/hud/deploy/on_robot.sh install
```

`on_robot.sh status` shows the log, `code` the owner code, `uninstall` switches everything off for good.
After new code: `systemctl --user restart robocar-remote robocar-sound`. Settings: block `hud` in `settings.yaml`.

**Become the owner:** open `/owner` and enter the code. It works once, the browser then stays the owner for 30 days.
**Everything at once:** `/util` shows every value the robot sends, graphs, map, lidar and the lane picture. Anybody with the
passcode can look, only the owner gets the buttons there.
**Visitors:** `https://ros.gehrman.me/login#PASSCODE` logs in by itself, so it can go into a QR code.
`https://ros.gehrman.me/login?presentation#PASSCODE` does the same and opens the slides.

**Start/kill engine** on the owner's page plays an engine starting or dying. It changes only the sound, never the motors.
The engine is off after power-on (`self.on` in `sound.py`, class `Engine`) and is heard only with AUDIO ON.

**Sounds:** any format ffmpeg reads, in `~/hud/sounds` on the robot. Restart `robocar-sound` after adding files.

```text
board/*.mp3              soundboard, the file name picks the button: boom.mp3 gets static/keys/boom.webp
songs/<stage>/*          loops from that stage on; songs/default/* for stages without their own
driver/<stage or event>/*    one is picked at random
stages: idle wait_green start blocks parking gate finish done
events: brake_hold avoiding_obstacle obstacle lane_lost
```

The deck shows the 19 sounds listed at the top of `static/app.js`; a sound that is not on the robot is dark. One slot is left:
the first file without a picture gets it, with its name. For more, add a picture and a line in `app.js`.
**QUIET** switches AUDIO off for 1.6 s: the robot then throws away everything that was playing.

**Map on `/` and `/drive`:** the robot's own position drifts, so on autopilot the map puts it on the nearest piece of road that
fits the checkpoint. The raw position is on `/util`.

## Robot, one-way version

Needed only without the phone program. New dependencies: none. It uses `rclpy`, `cv_bridge`, OpenCV, NumPy and PyYAML, which the race code already needs.
`tools/start_robot.sh` starts and stops it with every run. It uses the code from the repository and needs only
the key file on the robot: `~/hud/config.robot.json`. To turn it off: `hud_enabled: false` in `settings.yaml`, or
`hud_enabled:=false` for one start.

To run it by hand without the repository, copy only `robot_node.py`, `sender.py`, `wsclient.py` and `config.robot.json`, for example to `~/hud`.
`--track` must point to the robot's own copy of `track.yaml`, and the ROS domain must match `start_robot.sh` (69).

```bash
source /opt/ros/lyrical/setup.bash
ROS_DOMAIN_ID=69 python3 ~/hud/robot_node.py --track PATH_TO_REPO/src/rover_contest/config/track.yaml
```

It subscribes only, lowers its own priority (nice 15) and sends at most 5 pictures a second in total, alternating
camera and annotated. `--frames raw`, `debug` or `none` reduces the load. Run and commit appear only while
`record_run.py` is writing to `~/runs` (commit needs `meta.json`).

**Before using it in a scored run:** drive once with it and once without, and compare the camera age in
`/lane/status` and `ros2 topic hz /cmd_vel`. If they differ, leave it off.

## VPS with nginx (Daniel runs these)

The robot opens the connection to the server and sends new data every 0.2 s. Nothing ever connects to the robot,
so it needs no VPN, open port or fixed address, only internet access.

`<vps>` is the name used after `ssh`. The DNS record of `ros.gehrman.me` must already point to the VPS.
Port 8088 stays closed to the outside, only nginx talks to it.

1. Mac, create the secrets and copy the files:

   ```bash
   cd "/Users/danielgehrman/Documents/Programming/Uni/робототехника РОБОТ/repo/hud"
   /Volumes/SSD/Programming/ROS/venvs/autorace/bin/python make_config.py --public https://ros.gehrman.me --passcode 'YOUR_PASSCODE'
   ssh <vps> mkdir -p ros-hud
   scp -r relay.py control.py requirements.txt static deploy config.vps.json <vps>:ros-hud/
   ```

2. VPS, install the Python server (Debian/Ubuntu):

   ```bash
   sudo apt install python3-venv
   sudo useradd --system --shell /usr/sbin/nologin ros-hud
   sudo mkdir -p /opt/ros-hud
   sudo cp -r ~/ros-hud/. /opt/ros-hud/
   rm ~/ros-hud/config.vps.json
   sudo python3 -m venv /opt/ros-hud/venv
   sudo /opt/ros-hud/venv/bin/pip install -r /opt/ros-hud/requirements.txt
   sudo chown -R root:ros-hud /opt/ros-hud
   sudo chmod 640 /opt/ros-hud/config.vps.json
   sudo cp /opt/ros-hud/deploy/ros-hud.service /etc/systemd/system/
   sudo systemctl daemon-reload
   sudo systemctl enable --now ros-hud
   curl -sI http://127.0.0.1:8088/
   ```

   The last command should show `302` and `Location: /login`.

3. VPS, add the site to nginx. `nginx -t` checks the config; if it reports an error, do not reload.

   ```bash
   sudo cp /opt/ros-hud/deploy/nginx-ros-hud.conf /etc/nginx/sites-available/ros-hud
   sudo ln -s /etc/nginx/sites-available/ros-hud /etc/nginx/sites-enabled/ros-hud
   sudo nginx -t && sudo systemctl reload nginx
   sudo apt install certbot python3-certbot-nginx
   sudo certbot --nginx -d ros.gehrman.me --redirect
   ```

   Do not log in before certbot is done: until then the passcode would travel unencrypted.
   If this nginx has no `sites-enabled` folder, put the file into `/etc/nginx/conf.d/ros-hud.conf` instead.

4. Open <https://ros.gehrman.me>. Without a robot it shows NO SIGNAL after login, which is correct.
   To test without the robot, replay a recording from the Mac:
   `/Volumes/SSD/Programming/ROS/venvs/autorace/bin/python replay.py --config config.robot.json`

**Update later:**

```bash
scp -r relay.py control.py static <vps>:ros-hud/
ssh -t <vps> 'sudo cp -r ~/ros-hud/. /opt/ros-hud/ && sudo chown -R root:ros-hud /opt/ros-hud && sudo systemctl restart ros-hud'
```

**Upload:** the robot sends each video once, the VPS sends it to every viewer. 50 viewers x 1.2 Mbit/s = 60 Mbit/s.

## Messages

- `hello` (JSON, once per connection): `source` (`robot` or `replay`), `session`, `track` (contents of `track.yaml`).
- `state` (JSON, up to 5/s): `seq`, `t`, `mono` and `robot_time` (robot clocks), `round_trip_s`, `attempt`, `align`,
  `meta` (run, commit, branch, dirty), `logs`, and `odom`, `cmd`, `lane`, `mavlink`, each as `{age_s, data}`
  with `data` exactly as the topic had it. `scan` is `{age_s, n, pose, pts}`.
- Picture (binary, up to 5/s): one line of JSON (`kind`, `age_s`, `mono`), a newline, then the JPEG. Used by the older
  version, and by `remote.py` when there is no ffmpeg or a browser cannot play the video.
- Video (binary, own connection `/video`): the same with one H.264 picture; keyframes also carry the decoder settings.
- Commands (own connection `/commands`): JSON, for example `{"cmd": "drive", "speed": 0.5, "turn": 0}`. Late ones are dropped.
- The relay adds `delay_s` (how late the message was) and `relay_clock`, and sends `relay` every 0.5 s so the page
  can tell "robot gone" from "relay gone".

The sender waits for the relay's `ack` before sending again, so a slow network skips data instead of building a
backlog.

## Reading the map

- The trail is `/odom` as reported. The only change is one fixed shift and rotation, printed under the map. It is taken
  when control is switched on, the moment `lane_follower` restarts its course, and assumes the robot stood at `spawn`
  in `track.yaml`. If it stood elsewhere, use `--start x,y,degrees`.
- Switching control on again starts a new attempt with a new trail.
- In `run_20261225_152319` odometry reads about 1.35x too long, so the trail leaves the track.
- Lidar points use the pose known when the scan arrived. In a recording that pose can be 0.2 s old, so walls smear
  a little in fast turns even without drift.
- A gap in the trail means data was missing there. A page opened mid-run gets the trail, but not older lidar points.
