#!/usr/bin/env bash
# The modem, OTA, watchdog and device-ID code is shared by the DTMS and
# swapper firmware. Arduino can only include files from a sketch's own
# folder, so each sketch has a copy. This fails if the copies differ.
#
# To change one of these files: edit it in one folder, then copy it to the
# other (for example: cp Dtms/ota.h swapper/ota.h).
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SHARED=(simcom_gsm.h ota.h watchdog.h device_id.h)

status=0
for f in "${SHARED[@]}"; do
  if ! cmp -s "$REPO/Dtms/$f" "$REPO/swapper/$f"; then
    echo "Shared file differs: Dtms/$f vs swapper/$f"
    status=1
  fi
done

if [ "$status" -eq 0 ]; then
  echo "Shared files identical: ${SHARED[*]}"
else
  echo "Copy the edited version to the other folder so both match."
fi
exit "$status"
