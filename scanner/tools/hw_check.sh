#!/bin/sh
# On-device hardware checklist (installed to /usr/lib/scanner/hw_check.sh). Run on the Pi as user scanner,
# WITHOUT sudo: it checks that the cameras, /sys/class/pwm and the GPIO chip work for the normal user (groups
# video and gpio, udev pwm rule). Point both cameras at a static, lit scene.
# Each step prints PASS/FAIL and its evidence. Exit 0 if every step passed, else 1.
#   SCANNER=/path/to/scanner  (default: scanner in PATH)   SCANNER_ARGS="--config /path/scanner.json"
#   OUT=/some/dir  (default: a new mktemp -d directory; snapshots and logs go there)
if [ "$(id -u)" -eq 0 ]; then
  echo "hw_check: do not run as root or with sudo: run it as user scanner, e.g. /usr/lib/scanner/hw_check.sh" >&2
  echo "          (root would hide permission problems that break 'scanner' for the normal user)" >&2
  exit 2
fi
SCANNER="${SCANNER:-scanner}"
SCANNER_ARGS="${SCANNER_ARGS:-}"
if [ -z "${OUT:-}" ]; then
  OUT="$(mktemp -d "${TMPDIR:-/tmp}/scanner_hw_check.XXXXXX")" || { echo "hw_check: mktemp -d failed" >&2; exit 2; }
fi
mkdir -p "$OUT"
echo "hw_check: output in $OUT (user $(id -un))"
FAILS=0

pass() { echo "PASS $1"; }
fail() { echo "FAIL $1"; FAILS=$((FAILS + 1)); }
evidence() { sed 's/^/     | /'; }
# Runs `scanner snapshot` with extra args; output in $OUT/snap.txt, returns scanner's exit code.
snap() {
  # shellcheck disable=SC2086
  "$SCANNER" $SCANNER_ARGS snapshot --out "$OUT" "$@" >"$OUT/snap.txt" 2>&1
}
# mean of camera $1 (0/1) from $OUT/snap.txt
mean_of() { sed -n "s/^cam$1 mean=\([0-9.]*\).*/\1/p" "$OUT/snap.txt"; }
dt_of() { sed -n 's/^dt_us=\(-\{0,1\}[0-9.]*\).*/\1/p' "$OUT/snap.txt"; }

echo "== 1. two imx296 cameras (rpicam-hello --list-cameras)"
if command -v rpicam-hello >/dev/null 2>&1; then
  # Only the listing lines ("0 : imx296 [...]") count: libcamera's log lines on stderr also mention imx296.
  rpicam-hello --list-cameras >"$OUT/cams.txt" 2>"$OUT/cams_log.txt"
  n=$(grep -cE '^[[:space:]]*[0-9]+ : imx296' "$OUT/cams.txt")
  evidence <"$OUT/cams.txt"
  if [ "$n" -eq 2 ]; then pass "1: $n imx296 cameras listed"; else fail "1: $n imx296 cameras listed, need exactly 2"; fi
else
  fail "1: rpicam-hello not installed (apt install rpicam-apps-lite)"
fi

echo "== 2. trigger mode (/sys/module/imx296/parameters/trigger_mode)"
P=/sys/module/imx296/parameters/trigger_mode
if [ -r "$P" ]; then
  v=$(cat "$P")
  echo "$P = $v" | evidence
  if [ "$v" = "1" ]; then pass "2: trigger_mode = 1"; else fail "2: trigger_mode = $v (options imx296 trigger_mode=1 in /etc/modprobe.d/imx296.conf)"; fi
else
  fail "2: $P missing (imx296 driver not loaded?)"
fi

echo "== 3. scanner status"
# shellcheck disable=SC2086
"$SCANNER" $SCANNER_ARGS status >"$OUT/status.txt" 2>&1
rc=$?
evidence <"$OUT/status.txt"
if [ "$rc" -eq 0 ]; then pass "3: scanner status exit 0"; else fail "3: scanner status exit $rc"; fi

echo "== 4. pair timing: 10 snapshots, max |dt_us| < 100"
max=""; ok=1
i=1
while [ $i -le 10 ]; do
  if snap; then
    dt=$(dt_of)
    echo "snapshot $i: dt_us=$dt" | evidence
    if [ -z "$dt" ]; then ok=0; else
      max=$(awk -v a="$dt" -v m="${max:-0}" 'BEGIN { if (a < 0) a = -a; print (a > m ? a : m) }')
    fi
  else
    ok=0; echo "snapshot $i failed:" | evidence; evidence <"$OUT/snap.txt"
  fi
  i=$((i + 1))
done
if [ $ok -eq 1 ] && awk -v m="$max" 'BEGIN { exit !(m < 100) }'; then pass "4: max |dt_us| = $max"
else fail "4: max |dt_us| = ${max:-?} (need < 100, all 10 snapshots ok)"; fi

echo "== 5. exposure follows the pulse width: mean(2000 us) / mean(1000 us) in 1.8..2.2 (static, lit scene)"
if snap --exp-us 1000; then m1a=$(mean_of 0); m1b=$(mean_of 1); else m1a=""; evidence <"$OUT/snap.txt"; fi
if snap --exp-us 2000; then m2a=$(mean_of 0); m2b=$(mean_of 1); else m2a=""; evidence <"$OUT/snap.txt"; fi
if [ -n "$m1a" ] && [ -n "$m2a" ]; then
  r0=$(awk -v a="$m2a" -v b="$m1a" 'BEGIN { if (b > 0) printf "%.3f", a / b; else print "inf" }')
  r1=$(awk -v a="$m2b" -v b="$m1b" 'BEGIN { if (b > 0) printf "%.3f", a / b; else print "inf" }')
  echo "cam0 mean 1000us=$m1a 2000us=$m2a ratio=$r0; cam1 mean 1000us=$m1b 2000us=$m2b ratio=$r1" | evidence
  if awk -v a="$r0" -v b="$r1" 'BEGIN { exit !(a >= 1.8 && a <= 2.2 && b >= 1.8 && b <= 2.2) }'; then
    pass "5: ratios cam0 $r0, cam1 $r1"
  else
    fail "5: ratios cam0 $r0, cam1 $r1 (need 1.8..2.2; scene too dark/bright or static light flicker? black level?)"
  fi
else
  fail "5: snapshot failed"
fi

echo "== 6. laser gate: snapshot --laser vs without, means differ"
if snap; then l0a=$(mean_of 0); l0b=$(mean_of 1); else l0a=""; evidence <"$OUT/snap.txt"; fi
if snap --laser; then l1a=$(mean_of 0); l1b=$(mean_of 1); else l1a=""; evidence <"$OUT/snap.txt"; fi
if [ -n "$l0a" ] && [ -n "$l1a" ]; then
  echo "laser off: cam0 $l0a cam1 $l0b; laser on: cam0 $l1a cam1 $l1b" | evidence
  if awk -v a="$l0a" -v b="$l1a" -v c="$l0b" -v d="$l1b" 'BEGIN { exit !(b - a > 0.05 && d - c > 0.05) }'; then
    pass "6: laser raises the mean on both cameras"
  else
    fail "6: no clear difference (laser wiring GPIO23 / laser in view?)"
  fi
else
  fail "6: snapshot failed"
fi

echo "== 7. libcamera version"
dpkg -s libcamera0.8 2>/dev/null | grep '^Version' | evidence
echo "     reminder: check that this libcamera build has the camera_timeout_value_ms crash fix" \
     "(patchwork.libcamera.org patch 26809, May 2026) before relying on the 60 s timeout"

echo
if [ $FAILS -eq 0 ]; then echo "hw_check: all steps PASS"; exit 0; fi
echo "hw_check: $FAILS step(s) FAIL"
exit 1
