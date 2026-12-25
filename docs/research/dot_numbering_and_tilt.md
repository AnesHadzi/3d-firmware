# Tilt between poses: the dot ring numbered a quarter turn off

Date: 2026-12-25. Fix in firmware 0.2.76 and 0.2.77, not yet confirmed by a reboot test.

## Symptom

On a 12-pose box scan the poses do not line up. The merged box top is about 0.23 mm rms instead of
about 0.10 mm for a single pose, and the tilt differs from pose to pose. Some scans are good, others
are not, with no hardware change.

## Cause

- The disc has 72 dots on the bevel. Every 18th dot is large. The four large dots are identical, so
  the pattern repeats every 90 deg.
- The disc is slightly warped (a saddle, about 0.1 mm). The turntable calibration measures each dot's
  position, so the calibrated table contains this shape.
- The scan took the quarter turn from the last pose in `/run/scanner/scan/pose.json`. That file is
  lost at every reboot, and `turntable-calib` did not write it, although a calibration starts a new
  numbering.
- With the wrong quarter, the warp is applied rotated by 90 deg.

## Evidence (offline, recorded scans)

- The ring shape measured from a scan's own 12 poses matches the calibrated table to 0.013 mm, either
  directly or after renumbering by a quarter turn.
- Dot fit at a pose: about 0.4 px with the right numbering, about 0.7 px with the wrong one.
- Scans rebuilt with the corrected numbering:

| Scan | Merged box top, mm | Tilt varying between poses, deg |
|---|---|---|
| 11:51 | 0.242 -> 0.194 | 0.184 -> 0.059 |
| 12:02 (was right) | 0.140 | 0.022 |
| 12:12 | 0.225 -> 0.150 | 0.170 -> 0.060 |
| 0.2.75 scan 1 | 0.234 -> 0.195 | 0.144 -> 0.046 |
| 0.2.75 scan 2 | 0.221 -> 0.171 | 0.149 -> 0.031 |

## Solution (0.2.76)

- The disc position is kept in `<calib_dir>/disc_pose.json`, which survives a restart.
- `turntable-calib` writes it when the turn ends, in the new numbering.
- Every pose measurement reads it to pick the quarter turn, then updates it.
- The log says `pose: the disc was last at turn X deg`, or warns that the position is not known.

No points need to be stored for this, and the numbering is right from the first pose.

### Limit

The disc must not turn more than 45 deg without a pose being measured: by hand, or with the Pose
button or `scanner move` (30 deg a press) twice in a row. If it does, run the turntable calibration
again.

### To confirm on the scanner

1. Install 0.2.76 and run the turntable calibration.
2. Scan the box.
3. Restart the Pi and scan again.

Both scans should show about 0.4 px dot fit at every pose and little change in tilt between poses.

## Other options, not built

| Option | For | Against |
|---|---|---|
| A dot on the flat top of the disc (or two, about 100 deg apart) | Each pose knows its numbering, also after hand turning | A large object can cover it; new calibration |
| Enlarge 3 ring dots (a pair, and a triple opposite) | Same, without a reprint | Painting; new calibration |
| Unevenly spaced large dots (0, 14, 30, 50) | Same, cleanest | Reprint |
| Try all four numberings after 12 poses | No hardware change | Known only at the end; needs a warped disc to tell them apart |
| Motor position | Cheap hint | Lost at power-off and by hand turning |

A flat disc with exactly placed dots would not care about the numbering: all four give the same
result.

## First scan on 0.2.76

Merged box top 0.130 mm (0.22 to 0.23 before), constant tilt 0.157 deg, varying tilt 0.045 deg,
dot fit 0.43 px. One scan only, so it does not yet rule out a right numbering by chance.

## Added in 0.2.77

**Last pose after the turn.** A full scan turns the disc 30 deg after its last pose, so the saved
position was 30 deg behind, and one Pose button press could break the numbering. The scan now
measures once more after the last turn.

**Dot centers.** The center is now the middle of the dot's outline at 25 % of its brightness, on a
6x enlarged copy, instead of a brightness-weighted centroid of the part above 50 %. Dot size and
shape are still judged at 50 %. Run on the pictures of the 0.2.76 scan with the firmware code:

| | Merged box top, mm | Constant tilt, deg | Varying tilt, deg |
|---|---|---|---|
| Before | 0.130 | 0.157 | 0.045 |
| New centers | 0.118 | 0.086 | 0.038 |

The turntable calibration has to be run again after the install. Detection takes about 0.18 ms per
dot instead of 0.016 ms (measured on a Mac, not on the Pi).

## What is in the 0.10 mm of a single pose (box top)

| Part | mm rms |
|---|---|
| Same at every pose: the box's own shape (and surface marks) | 0.087 |
| Random point noise | 0.049 |
| Changes with the pose | 0.023 |

To measure the scanner alone, scan a flat matte target.

## Still open

- Reboot test of the numbering fix.
- The Pi reports under-voltage (`vcgencmd get_throttled` = `0x50000`) with the 15 W supply.
