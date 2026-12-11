#!/bin/bash
# Usage: check_image.sh <image.img.xz>   (needs Docker)
set -euo pipefail
IMG="$(cd "$(dirname "$1")" && pwd)/$(basename "$1")"
if [ "${INSIDE_CHECK:-}" != 1 ]; then
  exec docker run --rm --privileged -e INSIDE_CHECK=1 -e CHECK_SHOW_LOOPS="${CHECK_SHOW_LOOPS:-}" -e EXPECT_DEB="${EXPECT_DEB:-auto}" -e SSH_LOGIN="${SSH_LOGIN:-key}" -v "$IMG:/image.img.xz:ro" \
    -v "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/check_image.sh:/check.sh:ro" \
    debian:trixie bash /check.sh /image.img.xz
fi
apt-get update -qq >/dev/null && apt-get install -y -qq xz-utils mount fdisk util-linux >/dev/null
TMP=/tmp/check.img
xz -dc "$1" > "$TMP"
LOOP="$(losetup -fP --show "$TMP")"
cleanup() {
  umount /mnt/boot 2>/dev/null || true
  umount /mnt/root 2>/dev/null || true
  losetup -d "$LOOP" 2>/dev/null || true
  rm -f "$TMP"
  [ -z "${CHECK_SHOW_LOOPS:-}" ] || { echo "losetup -a after cleanup:"; losetup -a; }
}
trap cleanup EXIT
# in containers the partition nodes may be missing; create them
for p in 1 2; do
  [ -b "${LOOP}p$p" ] || { mm="$(cat /sys/class/block/$(basename "$LOOP")p$p/dev)"; mknod "${LOOP}p$p" b "${mm%:*}" "${mm#*:}"; }
done
mkdir -p /mnt/boot /mnt/root
mount -o ro "${LOOP}p2" /mnt/root
mount -o ro "${LOOP}p1" /mnt/boot
R=/mnt/root
FAIL=0
chk() { # name, command...
  local n="$1"; shift
  if "$@" >/dev/null 2>&1; then echo "PASS: $n"; else echo "FAIL: $n"; FAIL=1; fi
}
for line in "# scanner3d" "camera_auto_detect=0" "dtoverlay=imx296,always-on,cam0" \
            "dtoverlay=imx296,always-on,cam1" "dtparam=i2c_arm=on" "dtoverlay=pwm,pin=18,func=2" \
            "gpio=23,24=op,dl" "enable_uart=1" "dtparam=uart0_console"; do
  chk "config.txt: $line" grep -qxF "$line" /mnt/boot/config.txt
done
chk "Wi-Fi country set (cmdline.txt cfg80211.ieee80211_regdom)" grep -q 'cfg80211.ieee80211_regdom=[A-Z][A-Z]' /mnt/boot/cmdline.txt
chk "imx296.conf trigger_mode=1" grep -q 'trigger_mode=1' $R/etc/modprobe.d/imx296.conf
chk "libcamera-timeout.yaml exists" test -f $R/etc/scanner/libcamera-timeout.yaml
# SSH_LOGIN=key (default) or password, matching how build.sh was run.
if [ "${SSH_LOGIN:-key}" = password ]; then
  chk "sshd allows password login" sh -c "! grep -rqiE '^\s*PasswordAuthentication\s+no' $R/etc/ssh/sshd_config $R/etc/ssh/sshd_config.d"
else
  chk "authorized_keys non-empty" test -s $R/home/scanner/.ssh/authorized_keys
  chk "sshd PasswordAuthentication no" grep -rqiE '^\s*PasswordAuthentication\s+no' $R/etc/ssh/sshd_config $R/etc/ssh/sshd_config.d
fi
chk "/var/lib/scanner/sessions exists" test -d $R/var/lib/scanner/sessions
chk "/var/lib/scanner/calib exists" test -d $R/var/lib/scanner/calib
if [ "${EXPECT_DEB:-auto}" = skip ] || ! [ -e $R/usr/bin/scanner ] && [ "${EXPECT_DEB:-auto}" != yes ]; then
  echo "SKIP: /usr/bin/scanner (image built without deb)"
else
  chk "/usr/bin/scanner exists" test -x $R/usr/bin/scanner
  chk "udev rule 99-scanner-pwm.rules" test -f $R/etc/udev/rules.d/99-scanner-pwm.rules
  chk "tmpfiles.d/scanner.conf" grep -q '^d /var/lib/scanner ' $R/usr/lib/tmpfiles.d/scanner.conf
  chk "web UI index.html installed" test -f $R/usr/share/scanner/web/index.html
  chk "app updater installed" test -x $R/usr/lib/scanner/scanner-update
  chk "update public key installed" test -s $R/usr/share/scanner/update-key.pem
  chk "scanner-web.service enabled" test -L $R/etc/systemd/system/multi-user.target.wants/scanner-web.service
  chk "/etc/scanner3d-release exists" test -s $R/etc/scanner3d-release
  chk "three.module.js installed (libjs-three)" test -f $R/usr/share/javascript/three/build/three.module.js
fi
[ $FAIL = 0 ] && echo "ALL PASS" || { echo "SOME CHECKS FAILED"; exit 1; }
