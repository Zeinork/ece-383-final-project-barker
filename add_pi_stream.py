"""Add the arm camera (--pi-stream HOST:PORT) to Wynton's Omen programs.

Run once on the Omen, inside the duke_radar folder, after copying
pi_frame_client.py there:

    python add_pi_stream.py

It edits duke_vision_radar.py and calibrate_camera.py in place, keeping a copy
of each original as *.before_pi_stream. Each edit looks for an exact piece of
Wynton's code; if his copy has changed so that a piece is missing, nothing in
that file is changed and the script says which piece it could not find.
Running it again after success does nothing.
"""

from __future__ import annotations

import shutil
import sys
from pathlib import Path

MARKER = "PiFrameStream"

VISION_EDITS = [
    (
        "import",
        "from fast_inference import InferenceRuntime, LatestCapture\n",
        "from fast_inference import InferenceRuntime, LatestCapture\n"
        "from pi_frame_client import PiFrameStream\n",
    ),
    (
        "--pi-stream option",
        '    parser.add_argument("--picamera", action="store_true")\n',
        '    parser.add_argument("--picamera", action="store_true")\n'
        '    parser.add_argument("--pi-stream", metavar="HOST:PORT",\n'
        '                        help="arm camera frames from pi_camera_server.py, e.g. 127.0.0.1:8879")\n',
    ),
    (
        "option check",
        "    if args.video and args.aligned:\n",
        "    if args.pi_stream and (args.video or args.picamera):\n"
        "        parser.error('use only one of --pi-stream, --picamera, --video')\n"
        "    if args.video and args.aligned:\n",
    ),
    (
        "camera choice",
        "        if args.picamera:\n            from picamera2 import Picamera2\n",
        "        if args.pi_stream:\n"
        "            camera = PiFrameStream(args.pi_stream)\n"
        "        elif args.picamera:\n            from picamera2 import Picamera2\n",
    ),
    (
        "frame timestamp",
        "isinstance(camera, LatestCapture)",
        "isinstance(camera, (LatestCapture, PiFrameStream))",
    ),
]

CALIBRATION_EDITS = [
    (
        "--pi-stream option",
        "    parser.add_argument('--camera', type=int, default=0)\n",
        "    parser.add_argument('--camera', type=int, default=0)\n"
        "    parser.add_argument('--pi-stream', metavar='HOST:PORT',\n"
        "                        help='calibrate the arm camera through pi_camera_server.py')\n",
    ),
    (
        "camera choice",
        "    camera = cv2.VideoCapture(args.camera)\n"
        "    camera.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)\n"
        "    camera.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)\n",
        "    if args.pi_stream:\n"
        "        from pi_frame_client import PiFrameStream  # resolution is set on the Pi\n"
        "        camera = PiFrameStream(args.pi_stream)\n"
        "    else:\n"
        "        camera = cv2.VideoCapture(args.camera)\n"
        "        camera.set(cv2.CAP_PROP_FRAME_WIDTH, args.width)\n"
        "        camera.set(cv2.CAP_PROP_FRAME_HEIGHT, args.height)\n",
    ),
]


def patch(path: Path, edits) -> bool:
    """Apply all edits to path, or none. True if the file is (now) patched."""
    if not path.exists():
        print(f"MISSING  {path.name}: run this inside the duke_radar folder.")
        return False
    raw = path.read_bytes()
    crlf = b"\r\n" in raw
    text = raw.decode("utf-8").replace("\r\n", "\n")
    if MARKER in text:
        print(f"ALREADY  {path.name} already has --pi-stream; nothing to do.")
        return True
    for name, old, new in edits:
        count = text.count(old)
        if count != 1:
            print(f"STOPPED  {path.name}: expected the '{name}' code once, found it {count} times. "
                  "Nothing in this file was changed; send this message and the file for a manual edit.")
            return False
        text = text.replace(old, new)
    backup = path.with_name(path.name + ".before_pi_stream")
    shutil.copy2(path, backup)
    path.write_bytes((text.replace("\n", "\r\n") if crlf else text).encode("utf-8"))
    print(f"PATCHED  {path.name} (original kept as {backup.name})")
    return True


def main() -> int:
    folder = Path(sys.argv[1]) if len(sys.argv) > 1 else Path.cwd()
    if not (folder / "pi_frame_client.py").exists():
        print("Copy pi_frame_client.py into this folder first.")
        return 1
    results = [patch(folder / "duke_vision_radar.py", VISION_EDITS),
               patch(folder / "calibrate_camera.py", CALIBRATION_EDITS)]
    return 0 if all(results) else 1


if __name__ == "__main__":
    raise SystemExit(main())
