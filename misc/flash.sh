#!/bin/sh
# Waits for the DESKHOP drive (config mode: Left Ctrl + Right Shift + C + O) and copies
# the firmware to it. The board flashes itself, then updates the other board if the
# new firmware's version is higher.
#
# Usage: misc/flash.sh [firmware.uf2] [seconds to wait, default 30]
set -eu

ROOT=$(cd "$(dirname "$0")/.." && pwd)
UF2="${1:-$ROOT/build/dictation/deskhop-dictation-passthrough.uf2}"
WAIT="${2:-30}"
VOLUME=/Volumes/DESKHOP

if [ ! -f "${UF2}" ]; then
  echo "No firmware at ${UF2}" >&2
  exit 1
fi

echo "Waiting up to ${WAIT}s for ${VOLUME}..."
i=0
while [ ! -d "${VOLUME}" ]; do
  if [ "$i" -ge "$WAIT" ]; then
    echo "${VOLUME} didn't appear. Is the board in config mode?" >&2
    exit 1
  fi
  sleep 1
  i=$((i + 1))
done

# Give macOS a moment to finish mounting it
sleep 1
echo "Copying $(basename "${UF2}")..."
cp "${UF2}" "${VOLUME}/"
echo "Done. The board will verify, flash and reboot, then update the other board (LED blinks)."
