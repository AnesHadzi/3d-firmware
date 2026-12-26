# Tilt between poses: the dot ring numbered a quarter turn off

Date: 2026-12-25. Fixed in firmware 0.2.78 with the disc offset (below); confirmed on the first 0.2.78 scan (12 of 12 poses).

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

## Solution (0.2.78): the disc's offset from the motor axis

The disc center sits about 2.6 mm off the motor axis. The direction of that offset turns with the
disc, so it is an absolute angle mark: it needs no motor position and nothing kept between scans, and
it does not care how the disc was turned by hand.

- `turntable-calib` stores the offset in the disc's frame (`center_offset_mm` in `calib.json`). Run it
  once after installing 0.2.78.
- A dot search with no expected angle (the first station, `pose`) picks the quarter turn whose offset
  direction fits.
- Stations 2 to 12 of a scan take the quarter turn nearest the motor's step from the station before
  (0.2.84: a turntable moved after its calibration must not turn single stations; 0.2.88: whatever the
  dots score, after one scan in which a station came out 90 deg off).
- A scan first turns the disc home (offset toward camera 0), so all scans start from the same view.
- Below 1 mm of offset it is not used; then only the previous pose says which quarter turn, and the
  log warns.
- The product disc gets a physical 0 mark instead.

Direction of the offset minus the measured turn, on the recordings made with the current mounting:

| Numbering | Scans | Reading, deg |
|---|---|---|
| Right | box 1225b, run1/run2 0.2.75, run1 0.2.76, run1 0.2.77 | 98 to 113 |
| Quarter turn off | box 0.2.74, flat plate at 0, 45 and 90 deg | 8 to 21 |

The decision limit is 45 deg to each side. The offset's size was 2.2 to 3.6 mm (largest with the
plate standing on edge).

## Earlier attempt (0.2.76, removed): saved disc position

The last disc position was kept in `<calib_dir>/disc_pose.json`. It failed as soon as the disc was
turned more than 45 deg by hand, for example when an object was put on it (flat plate scan: merged
0.203 mm, 0.121 mm after renumbering).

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

## Added in 0.2.77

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

## Flat plate, one pose

| Plate | rms about a plane, mm | noise within 1 mm cells, mm |
|---|---|---|
| Flat on the disc | 0.072 | 0.068 |
| 45 deg (29 deg measured) | 0.078 | 0.074 |
| 90 deg (88 deg measured) | 0.051 | 0.049 |

The 0.2.78 scan keeps a few raw laser pictures per station (`laser_images/`, named by the `frame`
column of the points) for work on this noise.

## Laser peak (0.2.80)

Raw laser pictures of the flat plate, noise of a 3D point against a straight line:

| Line center from | Noise, mm |
|---|---|
| Part above 50 % of the peak (up to 0.2.79) | 0.084 |
| Above background + 15 %, after 0.7 px smoothing over neighboring lines | 0.037 |

Settings `peaks.tail_level` and `peaks.smooth_px` (0 = off). Not yet checked: a constant offset on a
real scan, dark or shiny surfaces, the frame rate on the Pi.

## Still open

- A light object can creep on the disc during the moves: the flat plate turned 3.7 deg over one scan,
  measured in the laser-off station pictures (closes to 0.01 deg). The pose cannot see this.
- The Pi reports under-voltage (`vcgencmd get_throttled` = `0x50000`) with the 15 W supply.
