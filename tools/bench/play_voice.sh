#!/usr/bin/env bash
# Play a recording on the aux-board speaker (IO5).
#
#   ./play_voice.sh                      plays voice_test/recording.m4a (not in the repo)
#   ./play_voice.sh ~/some/other.m4a     plays another recording
#   ./play_voice.sh --drive 4 rec.m4a    louder, rougher (default 2.5, 1 = off)
#
# Converts the recording (voice_test/make_voice.py), builds voice_test and
# flashes it to the ESP32. The ESP then repeats the clip every 3 s with the
# joystick cut. This REPLACES the firmware on the ESP (normally
# firmware/) until that is flashed back.
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
PROJ="$HERE/voice_test"

drive=()
if [[ "${1:-}" == "--drive" ]]; then
    drive=(--drive "$2"); shift 2
fi
REC="${1:-$PROJ/recording.m4a}"

echo "== converting $REC"
python3 "$PROJ/make_voice.py" "${drive[@]}" "$REC"

echo "== building"
# shellcheck disable=SC1091
. "$HOME/esp/esp-idf/export.sh" >/dev/null 2>&1
cd "$PROJ"
idf.py build >/dev/null

PORT="$(ls /dev/serial/by-id/* /dev/ttyUSB* 2>/dev/null | head -n1 || true)"
if [[ -z "$PORT" ]]; then
    echo "!! ESP32 not found on USB (no /dev/serial/by-id, no /dev/ttyUSB*)."
    echo "   Plug it in, check it has power, and run this again."
    exit 1
fi
echo "== ESP32 on $PORT"

echo
echo "Put the ESP in download mode: hold BOOT, tap EN, release BOOT."
read -rp "Press Enter when done (Ctrl+C to cancel)... "

python -m esptool --chip esp32 -p "$PORT" -b 460800 \
    --before no_reset --after no_reset write_flash "@build/flash_args"

echo
echo "Flashed. Tap EN to start it: the speaker repeats your clip every 3 s."
echo "Watch the log (optional):  . ~/esp/esp-idf/export.sh && idf.py -p $PORT monitor"
