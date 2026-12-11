#!/usr/bin/env bash
# Usage: tools/flash_sd.sh diskN [image.img.xz]   (macOS)
# Writes the newest deploy/scanner3d-*.img.xz (or the given image) to an external SD card.
# Refuses internal disks and disks over 128 GB; asks before writing.
set -euo pipefail
HERE="$(cd "$(dirname "$0")/.." && pwd)"
DISK="${1:?usage: $0 diskN [image.img.xz]}"
DISK="${DISK#/dev/}"
IMG="${2:-$(ls -t "$HERE"/deploy/scanner3d-*.img.xz | head -1)}"
[ -f "$IMG" ] || { echo "no image: $IMG" >&2; exit 1; }

info="$(diskutil info "/dev/$DISK")"
grep -Eq 'Device Location: +External|Removable Media: +Removable' <<<"$info" \
  || { echo "/dev/$DISK is not an external/removable disk" >&2; exit 1; }
bytes="$(awk -F'[()]' '/Disk Size/ {print $2; exit}' <<<"$info" | awk '{print $1}')"
[ "${bytes:-0}" -gt 0 ] && [ "$bytes" -le 137438953472 ] \
  || { echo "/dev/$DISK size ${bytes:-?} bytes is outside 1 B..128 GB" >&2; exit 1; }

diskutil list "/dev/$DISK"
echo "Image: $IMG"
read -r -p "ERASE /dev/$DISK and write the image? type yes: " ok
[ "$ok" = yes ] || { echo aborted; exit 1; }

diskutil unmountDisk "/dev/$DISK"
echo "Writing (a few minutes; Ctrl-T shows progress)..."
xzcat "$IMG" | sudo dd of="/dev/r$DISK" bs=4m
sync
diskutil eject "/dev/$DISK"
echo "Done. Put the card in the Pi 5, connect Ethernet, then: ssh scanner@scanner3d.local"
