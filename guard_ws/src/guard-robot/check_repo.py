"""List the teammate files this repo still needs, and where each goes.

    python3 check_repo.py

Exit code 0 when everything required is present.
"""

from pathlib import Path

ROOT = Path(__file__).resolve().parent

REQUIRED = [
    ("guard_robot/guard_robot/scripts/arm.py", "Caleb's arm.py (included)"),
    ("pi/ultrasonic_pi.py", "Wynton's ultrasonic_pi.py (included)"),
    ("pi/say_insult.py", "Curran's say_insult.py (included; face_server.py reads its schedules)"),
    ("pi/insult_0.wav", "Curran's audio"),
    ("pi/insult_1.wav", "Curran's audio"),
    ("pi/insult_2.wav", "Curran's audio"),
    ("pi/final_statement.wav", "Curran's audio"),
]
OPTIONAL = [
    ("guard_robot/guard_robot/scripts/table.py", "Lab 6 table.py, so MoveIt avoids the table"),
    ("face_tools/audio_generation.py", "Curran's insult generator (included)"),
    ("face_tools/mouth_timing.py", "Curran's mouth-schedule generator (included)"),
]


def main() -> int:
    missing = [(path, what) for path, what in REQUIRED if not (ROOT / path).exists()]
    for path, what in REQUIRED + OPTIONAL:
        mark = "ok     " if (ROOT / path).exists() else ("MISSING" if (path, what) in missing else "absent ")
        print(f"{mark} {path:48} {what}")
    if missing:
        print(f"\n{len(missing)} required file(s) missing: copy them into the paths above, then commit.")
        return 1
    print("\nAll required files present.")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
