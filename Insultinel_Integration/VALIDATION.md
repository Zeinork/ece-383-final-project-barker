# Validation record

This package was checked locally with Python 3.12.16 on Linux. No team devices
were accessed, and no services were installed on a Pi or robot computer.

## Passed

- `python3 -m unittest discover -s tests -v`: **56 tests passed**.
- `python3 -m compileall -q linux pi tests`: Python syntax checks passed.
- `bash -n linux/start_linux.sh pi/start_pi.sh pi/install_services.sh`: Bash
  syntax checks passed.
- An eight-second `run_insultinel.py --demo` completed startup, scanning,
  confirmation, forward motion, speech, return, and renewed scanning with the
  dry adapters, then exited successfully with speech disabled.
- The Linux launcher completed a short demo and stopped its owned controller.
- The Pi foreground launcher started both workers in dry-run mode and cleaned
  them up on termination.
- Unchanged receiver, zone policy and sensor files were compared byte-for-byte
  against the supplied FP16 runtime archive. All four WAV files were compared
  byte-for-byte against the supplied recordings. Schedule data was compared
  exactly against the original Python literal values.

The automated checks cover target identity/confirmation, cached-frame handling,
normal target loss, stale streams, failed and timed-out motion, delayed goal
acceptance, cancellation during planning, late cancellation/new-motion races,
persistent versus transient cancellation API failures, and measured joint
settling before returning.

They also exercise actual loopback TCP delivery and acknowledgements, command
replay/timestamp rejection, a stalled-controller lease, socket disconnects,
watchdog expiry during clips and gaps, interruptible audio with fake players,
audio/GPIO error cleanup, duplicate-service port ownership, and supervisor
cleanup order. One integration test starts the actual controller in a separate
Python process against a test vision publisher and Pi command server. It uses
a simulated arm and no GPIO/audio worker.

## Required equipment checks

The following have not been validated here:

1. Real ROS/MoveIt startup, installed course package compatibility, arm joint
   conventions/limits, physical cancellation, and attached-head clearance.
   `arm.poses_verified` remains `false` in the delivered configuration.
2. Pi GPIO access, mouth travel and timing, speaker routing, Bluetooth
   reconnection and buffered audio stop latency.
3. Campus-network connectivity, SSH host keys/accounts and forwards, and the
   actual machines' clock synchronization.
4. Windows PowerShell execution of the launcher; PowerShell is unavailable in
   this test environment. Its process and argument handling received code
   review but was not executed.
5. Target association and continued visibility while the physical head scans
   and moves forward. The vision application and its models retain their
   existing behavior; no new accuracy or performance claims are made.

Read STARTUP.md for the staged setup and repeatable commands. If the optional
original-upload comparison test is run on a computer without that upload, it
skips that one comparison; the included schedule validation still runs.
