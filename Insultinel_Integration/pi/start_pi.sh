#!/usr/bin/env bash
# Foreground alternative to the optional user services. Ctrl+C stops both workers.
set -euo pipefail
script_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
pi_python="${PI_PYTHON:-python3}"
sensor_options=(--serve)
face_options=()
case "${1:-}" in
    '') ;;
    --dry-run) sensor_options+=(--simulate); face_options+=(--dry-run) ;;
    *) printf 'Usage: %s [--dry-run]\n' "$0" >&2; exit 2 ;;
esac
if (( $# > 1 )); then
    printf 'Usage: %s [--dry-run]\n' "$0" >&2
    exit 2
fi
children=()
cleaned_up=false
cleanup() {
    if "$cleaned_up"; then return; fi
    cleaned_up=true
    trap - INT TERM
    for child in "${children[@]}"; do kill -TERM "$child" 2>/dev/null || true; done
    for _ in {1..50}; do
        running=false
        for child in "${children[@]}"; do
            if kill -0 "$child" 2>/dev/null; then running=true; fi
        done
        if ! "$running"; then break; fi
        sleep .1
    done
    for child in "${children[@]}"; do kill -KILL "$child" 2>/dev/null || true; done
    for child in "${children[@]}"; do wait "$child" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
"$pi_python" -u "$script_dir/ultrasonic_pi.py" "${sensor_options[@]}" &
children+=("$!")
"$pi_python" -u "$script_dir/say_insult.py" "${face_options[@]}" &
children+=("$!")
printf 'Pi workers are running. Keep this terminal open; Ctrl+C stops them.\n'
set +e
wait -n "${children[@]}"
result=$?
set -e
printf 'A Pi worker exited (code %s); stopping both.\n' "$result" >&2
if (( result == 0 )); then result=1; fi
exit "$result"
