# Camera placement, lens and disc size

2026-12-30. Simulation only, nothing here is built or measured yet.

## Today (from the calibration)
- 6 mm F2.2 lenses (6.24 mm by calibration), 231 and 261 mm from the part, looking down 40-44 degrees, 86 mm apart.
- 19 degrees between the cameras at the part. The laser stands between them, its sheet 11 and 7 degrees from the cameras.
- The original design had 60 degrees between the cameras (30 to each side of the laser).

## How it was calculated
Four real parts (gear, latest-0247, box, hook), 15 positions x 3 tilts, shadows and picture limits of the laser and both cameras, dots visible on the disc.
The error across the line goes with distance / focal length at the same F number, and grows with a blurred or slanted line.
Check with gear-tilt-slip6 and the cameras where they are: 89 % of what the simulation sees was scanned, and it sees 79 % of what was scanned.
The error is for a point's depth noise compared with today. It is not checked against a rebuilt scanner, and edges of the mesh gain less, because the width of the laser line limits them.

## Results (angles are to each side of the laser; "seen" is the surface seen from 3 or more positions)
| Placement | Error | Seen, both cameras | Seen, one is enough | Gear seen, both | Fewest dots |
|---|---|---|---|---|---|
| Today | 1.00 | 95.7 % | 97.7 % | 87 % | 21 |
| 15 deg, 230 mm, 36 deg down, 6 mm | 0.69 | 94.5 % | 97.6 % | 84 % | 21 |
| **20 deg, 230 mm, 36 deg down, 6 mm** | **0.57** | 93.0 % | 97.3 % | 80 % | 21 |
| 25 deg, 230 mm, 36 deg down, 6 mm | 0.50 | 91.2 % | 97.1 % | 76 % | 21 |
| 20 deg, 215 mm, 36 deg down, 6 mm | 0.52 | 92.7 % | 97.2 % | 80 % | 17 |
| Today's place with 4 mm lenses | 1.77 | 95.9 % | 97.8 % | 87 % | 26 |
| 20 deg, 170 mm, 4 mm | 0.61 | 92.1 % | 97.2 % | 78 % | 19 |
| 20 deg, 285 mm, 8 mm, disc 145 mm | 0.55 | 93.4 % | 97.3 % | 81 % | 21 |

- Disc 145 instead of 180 mm: the error does not change, 0-5 more dots in view.
- Tilt 20 or 30 instead of 15 degrees: no gain. Both 15 and 30: 20 deg placement goes from 0.57 to 0.46 and the gear from 80 to 86 %, for 5 turns instead of 3.
- Laser on one side of both cameras: worse as long as both cameras must see the line.

## Where the lens centres go
Millimetres from the disc's axis, measured along and across the line from the disc to the laser; height above the disc's top. Both cameras aim at a point 25 mm in front of the axis, 5 mm above the disc.

| | Forward | To the side | Height | Base |
|---|---|---|---|---|
| Today, camera 0 | 221 | 49 | 150 | 86 |
| Today, camera 1 | 185 | 29 | 155 | |
| 15 deg | 180 | 48 each | 150 | 96 |
| 20 deg | 175 | 64 each | 150 | 127 |
| 25 deg | 169 | 79 each | 150 | 157 |

After a move: focus, then camera calibration, then turntable calibration. The calibration will warn that the angle is outside 24 +- 5 degrees (`limits.axis_angle_deg`); it is only a warning.

## With a 450 nm laser, a stepper for the laser, and the size (2026-12-30)
The first table assumed evenly spaced lines and a 0.3 mm line. Measured on gear-tilt-slip6: the line is 0.66 mm wide on the part (median, camera blur included), and the servo leaves 3 % of the 0.4 mm strips of one position without a line.
Assumptions: today's laser is red (650 nm), the new one has a 0.18 mm line, half of the noise is speckle. Between no speckle and all speckle the gain of the laser alone is about 8 to 31 %; 20 % is the middle.

| Placement | Today's laser + servo | 450 nm + servo | 450 nm + stepper | Depth x width x height, mm |
|---|---|---|---|---|
| Today | 1.00 | 0.80 | 0.80 | 432 x 335 x 322 |
| 15 deg, 230 mm, 6 mm | 0.68 | 0.54 | 0.54 | 379 x 335 x 302 |
| **20 deg, 230 mm, 6 mm** | 0.56 | 0.45 | 0.44 | 379 x 335 x 302 |
| 25 deg, 230 mm, 6 mm | 0.49 | 0.39 | 0.39 | 379 x 335 x 302 |
| 20 deg, 170 mm, 4 mm, laser 140 forward, 115 high | 0.61 | 0.49 | 0.49 | 339 x 335 x 267 |
| 20 deg, 155 mm, 4 mm, disc 145, laser 130 / 106 | 0.52 | 0.41 | 0.41 | 329 x 317 x 258 |
| 20 deg, 285 mm, 8 mm, disc 145, laser 253 / 190 | 0.53 | 0.42 | 0.42 | 452 x 319 x 342 |

- The size is the open rig without walls: disc and part swinging 15 degrees, tilt gearbox, motor and stand from the CAD (`tilt_stand.py`, axis 150 mm above the table), cameras, laser with a NEMA 17 (today: with the servo). The tilt motor is assumed on the side away from the laser. Pi and power supply are not in it.
- For the 6 mm rows except today the laser stands 180 mm forward and 150 mm high, between the cameras. The error is the same as with the laser where it is (253 / 190).
- A 40 mm wide stepper drive on each side of the laser fits between the cameras only from 20 degrees at 230 mm (cameras 64 mm to the side); with 4 mm lenses it must go behind or above.
- Direction of the tilt axis: no effect on the error. Across the laser direction: 40 mm less depth, 21 mm more width.
