# Dots fit badly: the cameras turn against each other while warming up

Date: 2026-12-29. Fixed in firmware 0.2.106 (needs a new turntable calibration).

## Finding

Scan of 2026-12-28 23:31, 5 minutes after power-on. The dots fitted to 0.41-0.75 px, in the calibration to 0.23 px. The error belongs to
the place in the picture, not to the dot, points opposite ways in the two cameras, and shrinks from station to station. Letting camera 1
turn against camera 0 explains it: 0.077 deg at station 1, 0.045 deg at station 9. Older scans show the same drift.

It had put the disc's pose off by 0.09-0.16 deg of tilt and 0.1-0.2 mm.

## Measured on the object (station against station, no dots involved)

| | rms, mm | median, mm |
|---|---|---|
| As scanned (0.2.105) | 0.103 | 0.047 |
| 0.2.106 code on the same recording, new dot table | 0.064 | 0.038 |
| After a perfect alignment (what is left is point noise) | 0.053 | 0.028 |

`run1-0280`, dot table from the scan's own dots: 0.099 -> 0.081 mm. With the old dot table the correction made that scan worse
(0.110 -> 0.123 mm), so it is only used with a table that was calibrated together with the cameras.

## Tried and not used

- Ellipse fitted to the dot's edge (four variants): 0.32-0.35 px in the calibration, the 25 % outline 0.21 px.
- Focal length and image centers fitted from the dots: the dots fit better (0.12 px), the object worse (0.079 mm).
