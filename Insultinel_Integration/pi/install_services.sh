#!/usr/bin/env bash
# Run as the logged-in Pi audio user, without sudo.
set -euo pipefail
if [[ "$EUID" == 0 ]]; then
    printf 'Run this as your normal Pi audio user, without sudo.\n' >&2
    exit 1
fi
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
pi_python="$(command -v "${PI_PYTHON:-python3}")"
"$pi_python" - "$script_dir" "$pi_python" <<'PY'
from pathlib import Path
import sys

project, python = sys.argv[1:]
def quote(value):
    if any(c in value for c in '\n\r\0'):
        raise ValueError('Unsupported character in installation path')
    return '"' + value.replace('\\', '\\\\').replace('"', '\\"').replace('%', '%%') + '"'

destination = Path.home() / '.config/systemd/user'
destination.mkdir(parents=True, exist_ok=True)
for name, script, arguments, after in (
    ('insultinel-ultrasonic', 'ultrasonic_pi.py', ' --serve', ''),
    ('insultinel-face', 'say_insult.py', '',
     'Wants=pipewire.socket wireplumber.service\nAfter=pipewire.service wireplumber.service\n'),
):
    unit = (
        '[Unit]\n'
        f'Description=Insultinel {name.removeprefix("insultinel-")} worker\n'
        f'{after}\n'
        '[Service]\n'
        'Type=simple\n'
        f'WorkingDirectory={quote(project)}\n'
        f'ExecStart={quote(python)} -u {quote(str(Path(project) / script))}{arguments}\n'
        'Environment=PYTHONUNBUFFERED=1\n'
        'Restart=on-failure\n'
        'RestartSec=2\n'
        'KillSignal=SIGINT\n'
        'TimeoutStopSec=5\n\n'
        '[Install]\n'
        'WantedBy=default.target\n'
    )
    path = destination / f'{name}.service'
    path.write_text(unit, encoding='utf-8')
    print(f'Installed {path.name}')
PY
systemctl --user daemon-reload
systemctl --user enable insultinel-ultrasonic.service insultinel-face.service
printf '\nEnabled user services. Stop manually running Pi workers before starting these:\n'
printf '  systemctl --user start insultinel-ultrasonic insultinel-face\n'
printf 'Check logs with:\n'
printf '  journalctl --user -u insultinel-ultrasonic -u insultinel-face -f\n'
printf '\nFor boot without a desktop login, enable lingering for this user with:\n'
printf '  sudo loginctl enable-linger %q\n' "$USER"
printf 'Also verify the user audio session and Bluetooth speaker are available after reboot.\n'
