#!/bin/sh
# Run on the Mac attached to the CM-530 even when logged in from Windows by SSH.
set -eu

label=${1:-lap}
port=${2:-/dev/cu.usbserial-AL00RFXJ}
case "$label" in
    ''|*[!A-Za-z0-9_-]*) printf '%s\n' 'Use a label containing letters, digits, _ or -.' >&2; exit 2 ;;
esac
if [ ! -t 0 ]; then
    printf '%s\n' 'This requires a terminal. When running an SSH command, add ssh -t.' >&2
    exit 2
fi
if [ ! -c "$port" ]; then
    printf 'Serial device unavailable: %s\n' "$port" >&2
    exit 2
fi
picocom=$(command -v picocom || true)
if [ -z "$picocom" ]; then
    for candidate in /opt/homebrew/bin/picocom /usr/local/bin/picocom; do
        if [ -x "$candidate" ]; then
            picocom=$candidate
            break
        fi
    done
fi
if [ -z "$picocom" ]; then
    printf '%s\n' 'picocom unavailable. Install it on the Mac with brew install picocom.' >&2
    exit 2
fi

cd "$(dirname "$0")"
LAB_RUN_ROOT=${LAB_RUN_ROOT:-lap-tests}
mkdir -p "$LAB_RUN_ROOT"
run=$(mktemp -d "$LAB_RUN_ROOT/$(date -u +%Y%m%dT%H%M%SZ)-$label-XXXXXX")
printf 'Test: %s\nUTC start: %s\nSerial: %s\n' "$label" "$(date -u +%FT%TZ)" "$port" > "$run/result.txt"
printf 'Log: %s/%s/console.log\n' "$PWD" "$run"
printf '%s\n' 'Before each lap: p prints HOME; g prints active settings. At finish: q, then Ctrl+A Ctrl+X.'
result=0
"$picocom" -b 57600 --logfile "$run/console.log" --send-cmd /bin/cat "$port" || result=$?
printf 'Console exit: %s\nUTC end: %s\n' "$result" "$(date -u +%FT%TZ)" >> "$run/result.txt"
if [ "$result" -eq 0 ]; then
    printf 'Lap seconds and result (example: 34.7 finished), or Enter to skip: '
    IFS= read -r lap || lap=
    printf 'Lap: %s\n' "${lap:-not recorded}" >> "$run/result.txt"
fi
printf 'Saved: %s/%s\n' "$PWD" "$run"
exit "$result"
