# Guard robot: start-to-finish setup and run guide

The arm camera (OV5647 "P5V04A SUNNY") and the HC-SR04 ride on the Kinova's end effector. The Pi captures frames and pings; the Omen runs Wynton's detector and shows the camera + radar window; the laptop runs ROS, the arm, and the brain; the Pi also drives Curran's talking face.

```
 END EFFECTOR: OV5647 camera + HC-SR04 (side by side, aimed the same way)
        | ribbon + 4 wires
 SENTINEL PI ---- ultrasonic_pi.py  :8766 ---+
   (SSH hub)  --- pi_camera_server.py :8769 -+--> OMEN: duke_vision_radar.py --pi-stream
              --- face_server.py    :8768 <-+     (camera + radar window, GPU models)
              <-- fusion output     :8767 <------ (arrives through the Omen's tunnel)
                        |                  |
                        +--> LAPTOP: fusion_receiver.py --ros -> guard_brain -> Kinova
                                         face_bridge.py <-> /guard/insult_cmd, /insult_status
```

Every machine only makes *outgoing* SSH connections to the Pi; no SSH server is needed on the Omen or laptop. Every port lives on `127.0.0.1` only.

## 1. What code goes on which device

| Device | Folder | Files | Source |
|---|---|---|---|
| **Sentinel Pi** | `~/guard` | `ultrasonic_pi.py` | Wynton (unchanged) |
| | | `pi_camera_server.py` | new |
| | | `face_server.py` | new (uses Curran's schedules) |
| | | `say_insult.py`, `insult_0.wav`, `insult_1.wav`, `insult_2.wav`, `final_statement.wav` | Curran (unchanged) |
| **Omen** | `...\Duke_Radar_Fusion\duke_radar` (existing install) | everything already there | Wynton |
| | | `pi_frame_client.py` | new |
| | | `add_pi_stream.py` (run once; adds `--pi-stream` to `duke_vision_radar.py` and `calibrate_camera.py`) | new |
| | | `tests\test_arm_camera.py` + a copy of `pi_camera_server.py` (optional: `python -m pytest tests\test_arm_camera.py`, no Pi needed) | new |
| **Arm laptop** | `~/guard_link` | `fusion_receiver.py`, `zone_policy.py` | Wynton (unchanged) |
| | | `face_bridge.py` | new |
| | `guard_robot` ROS package | `guard_brain.py` (updated), `arm.py`, `table.py` if you have it | Caleb |
| | anywhere | `test_guard_brain.py`, `test_face.py` | new |
| **Any PC, only when changing insults** | | `audio_generation.py`, `mouth_timing.py` | Curran: regenerate the .wav files, paste the new schedules into `say_insult.py`, copy both to the Pi |

## 2. Hardware

1. **Mount the sensors.** Put the camera and HC-SR04 on one bracket at the end effector, side by side and pointing the same way. That's what `--aligned` assumes. Keep the HC-SR04's Echo line on its voltage divider.
2. **Test the camera ribbon at full length first.** Long camera ribbons are a common cause of the capture timeouts the OV5647 had before, so run step 3's camera check with the *final* ribbon. If it times out, mount the Pi on the arm's base or forearm and use a shorter ribbon.
3. **Leave cable slack.** Allow for `joint_1`'s ±90° sweep and for the lunge, and route cables away from pinch points. The Gen3 Lite's payload is 0.5 kg, including the face.
4. **Move the face servo.** Its signal wire goes on physical pin 11 (BCM 17). The HC-SR04 is on BCM 23/24.
5. **Use Ethernet for the Pi if at all possible.** Camera frames (about 4-6 Mbit/s) and the Bluetooth speaker share the Pi 3B's single radio.
6. **Power.** Give the Pi a 5 V / 2.5 A supply. If the servo makes the Pi reset, power the servo separately with a shared ground.

## 3. One-time setup

**Sentinel Pi**
```bash
sudo apt update
sudo apt install -y python3-picamera2 python3-simplejpeg python3-lgpio python3-numpy \
                    pipewire pipewire-pulse wireplumber libspa-0.2-bluetooth
mkdir -p ~/guard                        # copy the Pi files from the table into it
rpicam-hello --list-cameras             # must list an ov5647
cd ~/guard && python3 pi_camera_server.py --check
```
- **If the camera check fails:** if `--list-cameras` shows nothing, reseat the ribbon (contacts face the right way at both ends). If it still shows nothing, add `camera_auto_detect=0` and `dtoverlay=ov5647` to `/boot/firmware/config.txt` and reboot. If frames stop after starting, look at `dmesg | tail` and the cable length and power.
- **Expected camera check result:** `OK: ... fps`, then `timestamps from sensor`, then open `camera_check.jpg` and check the image looks right.
- **Speaker:** pair it with `bluetoothctl` (`scan on` / `pair <MAC>` / `trust <MAC>` / `connect <MAC>`), then check `pw-play ~/guard/insult_0.wav` is audible.
- **Sensor:** `python3 ~/guard/ultrasonic_pi.py --samples 30` with a board at a tape-measured 1.0 m should show `valid: true`.
- **Clock:** `timedatectl` should say `System clock synchronized: yes`.

**Omen (PowerShell, in the duke_radar folder)**
```powershell
cd "$HOME\Downloads\Duke_Radar_Fusion\duke_radar"
.\.venv-cuda\Scripts\python.exe add_pi_stream.py     # prints PATCHED twice
w32tm /resync                                         # as administrator
```
If it prints `STOPPED`, nothing was changed. Send the message along with `duke_vision_radar.py` and someone can make the edit by hand.

**Arm laptop (in the same Linux environment where ROS runs; in WSL that means Ubuntu, not PowerShell)**
```bash
uname -r; systemd-detect-virt            # WSL2 / VM / native: tells you where you are
ssh-copy-id sentinel@172.28.184.107      # so the tunnel logs in without a password
mkdir -p ~/guard_link                    # fusion_receiver.py, zone_policy.py, face_bridge.py
# copy guard_brain.py into the guard_robot package, then: colcon build, and source it again
python3 -m pytest test_guard_brain.py test_face.py -q     # 34 passed
date -u                                  # compare with the Pi; in WSL, fix drift with: sudo hwclock -s
```

## 4. Startup, every time, in this order

**Pi: three SSH sessions (or tmux panes)**
```bash
python3 ~/guard/ultrasonic_pi.py --serve                    # Pi A: HC-SR04 pings
python3 ~/guard/pi_camera_server.py --serve                 # Pi B: arm camera frames
cd ~/guard && python3 face_server.py                        # Pi C: talking face
```

**Omen: PowerShell 1, one tunnel for all three streams.** It replaces the old `-L 8876` tunnel, so don't run both.
```powershell
ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -o ServerAliveCountMax=2 -L 127.0.0.1:8876:127.0.0.1:8766 -L 127.0.0.1:8879:127.0.0.1:8769 -R 127.0.0.1:8767:127.0.0.1:8767 sentinel@172.28.184.107
```

**Omen: PowerShell 2, the detector and its camera + radar window**
```powershell
cd "$HOME\Downloads\Duke_Radar_Fusion\duke_radar"
.\.venv-cuda\Scripts\python.exe duke_vision_radar.py --engine cuda --parallel-detectors --pi-stream 127.0.0.1:8879 --aligned --hfov 53.5 --range-host 127.0.0.1 --range-port 8876 --serve-fusion --zone-radius-m 4 --diagnostics
```
- **The window:** this opens the arm camera's view with person labels next to the radar map. Leave off `--headless`. Put the window on a projector or monitor plugged into the Omen.
- **After calibrating (section 5),** replace `--hfov 53.5` with `--calibration arm_camera_calibration.json`.

**Laptop: terminal 1, one tunnel for the fusion stream and the face**
```bash
ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -o ServerAliveCountMax=2 -L 127.0.0.1:8767:127.0.0.1:8767 -L 127.0.0.1:8768:127.0.0.1:8768 sentinel@172.28.184.107
```

**Laptop: one sourced ROS 2 terminal each.** All of them need the same `ROS_DOMAIN_ID`.
```bash
cd ~/guard_link && python3 fusion_receiver.py --ros          # 2: detector -> /guard/non_duke_distance
cd ~/guard_link && python3 face_bridge.py                    # 3: /guard/insult_cmd -> Pi face
<your Gazebo + MoveIt launch (sim.launch.py), or the Kinova hardware launch>   # 4
ros2 run guard_robot guard_brain                             # 5: patrol / lunge / insult
```

**Shutting down:** stop the brain first (Ctrl+C; the arm holds its position), then everything else in any order.

## 5. Calibrate the arm camera (once, before trusting the ±7.5° cone)

Print `checkerboard.svg`. With Pi B and the Omen tunnel running, on the Omen:
```powershell
.\.venv-cuda\Scripts\python.exe calibrate_camera.py --pi-stream 127.0.0.1:8879 --output arm_camera_calibration.json
```
Hold the board at 15+ varied positions (SPACE to save each one), then press C. Calibrate at the same resolution the Pi serves (640x480 by default). `--hfov 53.5` is only the OV5647's nominal field of view.

## 6. Check the data flow with nothing moving (brain NOT running)

Do these in order; each depends on the one before.

| # | Where | Do | Expect |
|---|---|---|---|
| A | Pi | `ss -ltn \| grep 87` | listening on 127.0.0.1:8766, 8768, 8769, and 8767 once the Omen tunnel is up |
| B | Omen | `.\.venv-cuda\Scripts\python.exe pi_frame_client.py 127.0.0.1:8879` (before starting the detector) | live arm view, roughly 10-15 fps, age under about 250 ms. If it says "dropping frames ... old", the link is too slow or the clocks disagree |
| C | Omen | start the detector | radar shows the live HC-SR04 badge; camera shows person boxes; `--diagnostics` prints status changes |
| D | Laptop | `python3 fusion_receiver.py --zone-only` (briefly, instead of `--ros`) | ~10 lines/s; Omen shows 1 connected reader |
| E | Room | stand still, plain shirt, about 2 m straight in front of the end effector | `active: true`, `no_duke_cue_in_green_zone`, `distance_m` matches a tape measure |
| F | Room | Duke merch / turn away / step aside / add a second person | `active: false` with `duke_cue_detected` / `apparel_uncertain` / `person_outside_green_cone` / `no_unique_matched_person` |
| G | Omen | stop the tunnel, then restart it | inactive within 0.5 s, then recovers on its own |
| H | Laptop | `--ros`, then `ros2 topic hz /guard/non_duke_distance` and `ros2 topic echo /guard/non_duke_distance --field range` | ~10 Hz; a number in E, `nan` otherwise |
| I | Laptop | with the face bridge running: `ros2 topic pub --once --qos-durability transient_local /guard/insult_cmd std_msgs/msg/Bool "{data: true}"` | face talks with mouth moving; `{data: false}` stops it at once; Ctrl+C on the bridge stops it within 2 s |

`stale_camera_or_clock_mismatch` almost always means the clocks disagree. Fix the clocks; don't loosen the checks.

## 7. Test the behavior in simulation (Gazebo) before the real arm

**First, a fake person, with no detector needed:**
```bash
FAKE_OK=1 ros2 run guard_robot guard_brain
ros2 topic pub -r 10 /guard/non_duke_distance sensor_msgs/msg/Range "{range: 1.5}"   # Ctrl+C = person leaves
```
**Then the real detector, but with the arm simulated.** The camera on the real end effector won't move, because only the simulated arm moves. That checks detection, the face and the timing, but not aiming.

| Situation | Expected |
|---|---|
| Patrol | 11° steps, holds 2.5 s at each so the camera gets steady frames |
| Plain shirt confirmed during a hold | lunge toward the `joint_1` angle where they were seen; insults start |
| Camera loses them during/after the lunge | up to REACQUIRE_GRACE + LOST_TIMEOUT (4 s) to be found again; insults continue meanwhile |
| Label flickers to uncertain under 2.5 s | insults continue |
| Duke merch / uncertain / second person / walks away, for 2.5 s | insults stop, arm returns to patrol |
| Receiver or a tunnel dies | target invalid after 0.5 s, insults stop after 2.5 s; never read as "nobody there" |
| Visual track ID changes | logged only; IDs are not identities |

## 8. Before moving the physical arm

1. **Measure the poses.** In RViz, set `PATROL_POSE` and `LUNGE_POSE` in `guard_brain.py`. Until then the lunge is a no-op.
2. **Patrol pose:** the camera should be level and high enough to see a standing person's shirt.
3. **Lunge pose:**
   - Keep the camera pointing the same way as in the patrol pose, so the person stays in view.
   - Keep the sensor more than 0.5 m (better 1 m) from where people stand, or the detector loses them.
   - Keep the arm's reach well short of anyone in the zone. The range is distance from the sensor and is never turned into a robot position.
4. **Start slow:** `PATROL_SPEED = LUNGE_SPEED = RETURN_SPEED = 0.1`, someone on the e-stop, and an empty zone. Then have a teammate stand 2 m or more away.
5. **WSL2 only:** from Ubuntu, `ping 192.168.1.10` (the Kinova's default address). If there's no reply, set `networkingMode=mirrored` in `%UserProfile%\.wslconfig` and restart WSL.

## Known limits

- **One echo can't confirm a person.** A single HC-SR04 echo cannot prove which object reflected it; association stays tentative.
- **Clothing labels aren't identity.** `no_duke_cue` describes visible merchandise, not enrollment, fandom, or identity.
- **Frame age adds up.** Network and inference both count toward the detector's 0.5 s freshness limit. Watch the frame age in step B, or run the detector with `--profile`.
