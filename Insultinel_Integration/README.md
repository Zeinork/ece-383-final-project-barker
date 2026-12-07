# Insultinel integration

This package connects your existing Windows Duke Radar application, a Linux
ROS 2 / MoveIt controller, and the Raspberry Pi mouth/speaker and HC-SR04.
It is a separate integration folder; keep your working vision installation.

## Start here

1. Extract this folder on Linux and the Pi. Keep the `pi` folder's WAV files
   beside its Python files. The Windows launcher can stay beside this README.
2. Run the hardware-free behavior demonstration on Linux or another computer:

   ```bash
   python3 linux/run_insultinel.py --demo
   ```

3. Follow **STARTUP.md** for the Pi, Omen, and Linux setup and launch commands.
4. Review `config.json` with the physical arm and your course's joint conventions.
   The supplied idle/lunge targets are proposed equivalents of the v4 plan,
   expressed in degrees. The arm adapter converts them to radians. They have
   **not** been validated on your robot. `arm.poses_verified` defaults to `false`;
   ROS motion requires explicitly checking the poses and changing this flag.
5. Check the components separately before using the combined hardware command.

The default controller modes simulate the arm and mouth. Real arm movement
requires `--arm ros`; sending real Pi commands requires `--face tcp`. The demo
always uses simulated components and does not connect to the Pi or vision.

## Where each component runs

| Computer | Files | Purpose |
|---|---|---|
| Windows Omen | Existing Duke Radar installation; `windows/start_windows.ps1` | Existing models, webcam and sonar association; starts both existing data tunnels and vision |
| Linux / ROS environment | `linux/run_insultinel.py`, `behavior.py`, `arm_control.py`, `face_client.py` | Target confirmation, scanning, forward motion, return motion, and mouth commands |
| Linux / ROS environment | `linux/fusion_receiver.py`, `linux/zone_policy.py` | Unchanged receiver and eligibility policy from your supplied FP16 runtime |
| Pi | `pi/ultrasonic_pi.py` | Unchanged distance server from your supplied FP16 runtime |
| Pi | `pi/say_insult.py`, `pi/mouth_schedules.json`, four WAV files | Interruptible mouth/audio service, retaining the supplied recordings and schedules |

Your existing `audio_generation.py` and `mouth_timing.py` remain preparation
tools. Run them only when changing recordings, then update the matching schedule
data. They are not needed during normal operation.

## Behavior

The controller waits for live vision and the selected face/arm backends, moves
to the proposed idle pose, and sweeps joint 1 in small segments. An eligible
target pauses the sweep. After the arm stops, the same target must remain
eligible for about two seconds before the forward motion begins. The facing
angle comes from measured joint state. Speech starts only after that movement
succeeds and a fresh eligible target is still available.

Normal target loss lasting about 0.2 seconds stops speech and returns the arm
to idle at the retained facing angle. Scanning resumes after the return.
Faults in motion, input freshness or the mouth connection stop speech and
latch a fault. Resolve the cause and restart the controller to re-arm it.
Shutdown requests cancellation and mouth closure before releasing resources.
Neither the controller nor the launcher opens or closes the arm's gripper.

The vision system's existing 0.5–4 m, +/-7.5 degree eligibility checks remain
in place. Uncertain labels, ambiguous matches and unusable sensor readings
never become an eligible person. The range is measured from the head sensor;
the forward motion uses a preset joint pose at the current facing angle.

## Configuration

| Setting in `config.json` | Default | Meaning |
|---|---|---|
| `controller.confirm_s` | 2.0 | Continuous eligible-target confirmation after stopping the scan |
| `controller.release_s` | 0.2 | Grace period for normal target loss |
| `controller.insult_range_m` | 4.0 | Activation limit, within the existing vision zone |
| `controller.source_timeout_s` | 0.5 | Maximum source age; existing receiver also enforces 0.5 s |
| `face.heartbeat_hz` | 10 | Repeated command updates to the Pi |
| `face.timeout_s` | 0.5 | Local command lease and acknowledgement freshness |
| `arm.scan_min_deg`, `arm.scan_max_deg` | -70, 70 | Joint-1 scanning bounds |
| `arm.scan_step_deg` | 5 | Target increment per scan segment |
| `arm.velocity_scale`, `arm.acceleration_scale` | 0.1 | MoveIt scaling factors |
| `arm.poses_verified` | false | Set only after checking the targets, limits and mounted-head clearance |
| `arm.use_sim_time` | false | ROS joint/motion clock mode; vision packet timestamps stay system/UTC time |

Camera exposure, model thresholds, camera rotation and GPU selection continue
to use your working Windows runtime. Mount camera and ultrasound rigidly with
their axes aligned, as required by its existing association rules.

The Pi servo retains physical pin 11 (BCM17), 125 degrees open, 165 degrees
closed, 50 Hz, a 0.2 s mouth offset and 2 s gaps. The ultrasonic service uses
BCM23/24 (physical pins 16/18). Each process releases only its own resources.
The Pi service CLI offers adjustments without editing code.

For a Linux VM that cannot reach the Pi directly, STARTUP.md also documents
the optional Omen mouth bridge (`-BridgeMouth` on Windows and
`--face-tunnel existing` on Linux). It carries commands over the same two SSH
connections already used for sensing and fusion.

## Checks you can repeat

From this folder, using Python 3.10 or newer:

```bash
python3 -m unittest discover -s tests -v
python3 -m compileall -q linux pi
python3 linux/run_insultinel.py --demo
```

The local tests exercise behavior transitions and TCP transport with simulated
hardware. They do not establish robot clearance, real controller cancellation,
GPIO timing under load, speaker routing, or Bluetooth output latency. Check
those on your equipment. In particular, verify that the target remains visible
through the forward motion and that the mouth/audio stop promptly mid-recording.

## Provenance

`fusion_receiver.py`, `zone_policy.py`, and `ultrasonic_pi.py` are copied without
changes from `Duke_Radar_FP16_Runtime.zip`. `mouth_schedules.json` comes from the
literal schedules in your supplied `say_insult.py`; the WAV files are byte-for-byte
copies. The new arm adapter uses the same named joints, planning group and
MoveIt approach demonstrated by the supplied course helpers. It does not modify
your Lab 6 coursework or depend on its block/pen routines.

The supplied Duke Radar license is retained in `licenses/DUKE_RADAR_LICENSE.txt`.
No neural-network weights, datasets, private keys, captured images, passwords,
or vision environment are included in this integration package.

Public API reference for the arm adapter:
[pymoveit2 upstream source](https://github.com/AndrejOrsula/pymoveit2/blob/main/pymoveit2/moveit2.py).
The course installation must provide `plan`, `execute`, `wait_until_executed`
and `cancel_execution`; its real cancellation behavior remains an on-device check.
