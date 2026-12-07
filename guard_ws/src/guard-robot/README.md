# Guard robot (Intro to Robotics final project)

Kinova Gen3 Lite with a talking face: patrols, spots a person with no visible Duke merch, lunges, and insults them.

| Folder | Runs on | Contents |
|---|---|---|
| `guard_robot/` | robot computer (VCM or lab PC) | ROS 2 package: `guard_brain`, `arm.py` |
| `robot_pc/` | robot computer | `fusion_receiver.py`, `zone_policy.py` (Wynton), `face_bridge.py` |
| `pi/` | sentinel Pi | `ultrasonic_pi.py` (Wynton), `pi_camera_server.py`, `face_server.py`, Curran's `say_insult.py` and audio |
| `omen/` | Omen | `pi_frame_client.py`, `add_pi_stream.py` (added to Wynton's install) |
| `tests/` | anywhere with Python 3 | `python3 -m pytest tests -q` (no ROS or hardware needed) |

`TEAM_STARTUP.md` covers wiring, tunnels, startup order and checks. Run `python3 check_repo.py` to see which teammate files still need copying in.

## Repository layout

```
guard-robot/                     clone into <workspace>/src/
  guard_robot/                   ROS 2 package (colcon builds only this)
    package.xml  setup.py  setup.cfg  resource/guard_robot
    launch/guard_sim.launch.py   brain + simulated detector + simulated face
    guard_robot/
      fake_person.py             ros2 run guard_robot fake_person   (stands in for Wynton's detector)
      fake_face.py               ros2 run guard_robot fake_face     (stands in for Curran's face)
      scripts/
        guard_brain.py           ros2 run guard_robot guard_brain   (patrol / lunge / insult)
        arm.py                   MoveIt helpers trimmed from Lab 6
        table.py                 (add from Lab 6: keeps MoveIt off the table)
  robot_pc/  pi/  omen/          live hardware code per device (COLCON_IGNORE)
  face_tools/                    Curran's insult/mouth generators (optional)
  tests/                         python3 -m pytest tests -q  (no ROS needed)
  TEAM_STARTUP.md  check_repo.py
```

## Simulation quickstart (VCM or lab computer)

From the `guard_ws.zip` workspace: unzip it in your home folder, so you have `~/guard_ws`. Set `LAB6_WORKSPACE` and `ROS_DOMAIN_ID` at the top of `~/guard_ws/guard_env.sh`, then:
```bash
source ~/guard_ws/guard_env.sh                       # ROS + Lab 6 (MoveIt, pymoveit2, Kinova model)
cd ~/guard_ws && colcon build --packages-select guard_robot --symlink-install
source ~/guard_ws/guard_env.sh                       # again, now that it's built
# every new terminal: source ~/guard_ws/guard_env.sh
# terminal 1: Lab 6's Gazebo + MoveIt launch (sim.launch.py)
# terminal 2:
ros2 launch guard_robot guard_sim.launch.py              # scenario:=flicker | duke | always | never
```
(Without the zip: `mkdir -p ~/guard_ws/src && cd ~/guard_ws/src && git clone <team repo URL> guard-robot`, copy `guard_env.sh` into `~/guard_ws/`, and continue the same way.)
The "demo" scenario loops: nobody for 10 s, a visitor for 15 s, nobody for 15 s. Expect a patrol, a lunge about 1 s after the visitor appears, `FACE SAYS: ...` lines in the terminal, then a return to patrol about 2.5 s after they leave. Record Gazebo and the terminal side by side for the GIF.

---

# Running it on a lab computer

A lab computer takes the "robot computer" role: it runs ROS 2, Gazebo/MoveIt (or the real Kinova), `guard_brain`, the detector receiver and the face bridge. The same steps work on the VCM; the differences are noted below.

## 1. Before you start: things that are different on a shared lab machine

- **Keep the arm private.** Every ROS 2 computer on the lab network can see every other one's topics. Another team's `/joint_states` or `/guard/...` could mix with yours. In *every* terminal, set a domain ID no other team uses. Your team number works.
  ```bash
  export ROS_DOMAIN_ID=42          # pick one; same value in every terminal; 0-101
  ```
  If everything runs on this one computer, also keep ROS traffic on this machine. That's `export ROS_LOCALHOST_ONLY=1` on Humble, or `export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` on Jazzy. Don't use it if ROS nodes on another machine need to connect.
- **Don't leave credentials behind.** Clone with HTTPS and a GitHub personal access token that only covers this repo. Let git forget it after two hours (below), rather than putting your SSH key on a shared account.
- **No sudo is needed.** Everything here uses ROS and the Python standard library, and the lab already has ROS, MoveIt, pymoveit2 and the Kinova packages from Lab 6.

## 2. Get the code (each session, or once if your files persist)

```bash
source /opt/ros/$ROS_DISTRO/setup.bash         # or the lab's own setup line from Lab 6
echo $ROS_DISTRO                               # humble or jazzy
mkdir -p ~/guard_ws/src && cd ~/guard_ws/src   # your own workspace; don't build inside the lab's
git config --global credential.helper 'cache --timeout=7200'
git clone https://github.com/TEAM/guard-robot.git      # username + access token when asked
cd guard-robot && python3 check_repo.py                 # every required line should say "ok"
python3 -m pytest tests -q                              # 34 passed
```
If the files persist between sessions, just `cd ~/guard_ws/src/guard-robot && git pull`.

## 3. Build on top of Lab 6

`arm.py` needs `pymoveit2` and the Kinova MoveIt setup from Lab 6. Source the lab's workspace first, so yours builds on top of it.
```bash
source /opt/ros/$ROS_DISTRO/setup.bash
source ~/LAB6_WORKSPACE/install/setup.bash     # the workspace you ran Lab 6 from (ask a TA if unsure)
cd ~/guard_ws
colcon build --packages-select guard_robot --symlink-install
source install/setup.bash
ros2 pkg executables guard_robot               # should list: guard_robot guard_brain
```
With `--symlink-install`, edits to existing Python files take effect at once. Rebuild only after adding files or programs.

To avoid repeating this in every terminal, save the lines in a file, for example `~/guard_env.sh`:
```bash
source /opt/ros/$ROS_DISTRO/setup.bash
source ~/LAB6_WORKSPACE/install/setup.bash
source ~/guard_ws/install/setup.bash
export ROS_DOMAIN_ID=42
```
Then start each terminal with `source ~/guard_env.sh`.

## 4. Simulate (the graded deliverable)

```bash
# terminal 1: Lab 6's Gazebo + MoveIt launch (the sim.launch.py you used before)
# terminal 2:
ros2 launch guard_robot guard_sim.launch.py
```
| Scenario (`scenario:=`) | What it shows |
|---|---|
| `demo` (default) | full cycle: patrol, lunge, insults, return |
| `flicker` | a 1 s label dropout does not interrupt the insults |
| `duke` | a Duke fan is ignored: the arm keeps patrolling |
| `always` / `never` | a visitor who never leaves / an empty room |

Expected: patrol in 11° steps with 2.5 s holds, a lunge about 1 s after the visitor appears, and a return to patrol 2.5 s after they leave. Measure `PATROL_POSE` and `LUNGE_POSE` in RViz, set them in `guard_brain.py` (`--symlink-install` means no rebuild), and record the GIF. To drive single steps by hand instead, run `ros2 run guard_robot guard_brain` and `ros2 run guard_robot fake_person --ros-args -p scenario:=always` in separate terminals.

## 5. Connect the real detector and face (optional for the sim, needed for the live demo)

The lab computer is on the campus network, so it connects straight to the Pi, just like the laptop in `TEAM_STARTUP.md`.

**Tunnel (lab computer, own terminal).** Type the Pi's password when asked, rather than leaving a key on the shared account.
```bash
ssh -N -o ExitOnForwardFailure=yes -o ServerAliveInterval=5 -o ServerAliveCountMax=2 -L 127.0.0.1:8767:127.0.0.1:8767 -L 127.0.0.1:8768:127.0.0.1:8768 sentinel@172.28.184.107
```
**Receiver and face bridge (each in a sourced terminal):**
```bash
cd ~/guard_ws/src/guard-robot/robot_pc && python3 fusion_receiver.py --ros
cd ~/guard_ws/src/guard-robot/robot_pc && python3 face_bridge.py
ros2 launch guard_robot guard_sim.launch.py fake_person:=false fake_face:=false
```
You can mix and match, for example the real detector with the simulated face: `fake_person:=false` only.
**Pi and Omen:** start them exactly as in `TEAM_STARTUP.md` section 4. The Omen's tunnel goes to the Pi and includes `-R 127.0.0.1:8767:127.0.0.1:8767`.

**Clocks:** check `date -u` on the lab computer against the Pi and the Omen. Lab machines are normally time-synced already.

**If the lab computer can't reach the Pi** (`ssh` times out): use the VCM as the meeting point instead. Section 7 covers that.

## 6. The physical arm (lab computer wired to the Kinova)

Use the lab's own hardware launch for the Gen3 Lite instead of the Gazebo one. Everything else stays the same. Go through `TEAM_STARTUP.md` section 8 first: real poses, slow speeds, someone on the e-stop. The arm's default address is `192.168.1.10`; `ping 192.168.1.10` should answer before you launch.

## 7. On the VCM instead

The same steps 2-4 work. For step 5, the VCM usually can't reach the Pi directly, so every device connects *to the VCM*.
- **Pi:**
  ```bash
  ssh -N -R 8768:127.0.0.1:8768 NETID@VCM_HOST
  ```
  This exposes the face to the VCM.
- **Omen:** use its normal tunnel to the Pi, plus a second one to the VCM:
  ```powershell
  ssh -N -R 8767:127.0.0.1:8767 NETID@VCM_HOST
  ```
- **VCM:** no tunnel needed; run `fusion_receiver.py --ros` and `face_bridge.py` as above.

## 8. Leaving the lab computer

```bash
cd ~/guard_ws/src/guard-robot && git status   # commit and push anything you changed
git push
git credential-cache exit                     # forget the token now
```
Stop every process (Ctrl+C) so the next team doesn't inherit a running arm node.
