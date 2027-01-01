# Plan: the scanner sets exposure, gain and limits itself

Written 2027-01-01. Built for objects of one color in 1.1.20, tested on saved pictures and with fake cameras, not yet on the scanner. Goal: black, white and mixed objects, any cloth or room light, without settings per object.

## What is known
- **Noise can be calculated.** Four scans (gain 1, 1, 3, 4): variance = about 0.5 + 0.11 x gain x (brightness - 60). At gain 4 that is 3 counts at brightness 80 and 14 at 500. One laser-off picture therefore gives the noise of every pixel.
- **A fixed limit does not fit.** Black gear, 14 ms, blur 1.5/1.2/1.5, replayed pictures (separate scans, so only a rough comparison):

| Gain | `laser_off_threshold` | Points on the gear | > 0.25 mm wrong |
|---|---|---|---|
| 1 | 30 | 1868 | 7.5% |
| 1 | 7 | 5300 | 14.8% |
| 3 | 30 | 4330 | 5.6% |
| 3 | 20 | 5445 | 5.7% |

- So gain helps a faint line, probably because at gain 1 it is only a few counts high. A very low limit at gain 1 lets in wrong points: 5 x noise alone is not enough, a smallest limit is needed too.
- The laser moves about 0.27 mm in 12 ms (period 10.12 s). A longer exposure smears the line, and above about 11.7 ms the cameras run below 60 pictures/s.
- The first swipe (probe) exists: at every station, full range, 10.4 s, own exposure (`servo_probe_exposure_us`), today only used to find the object.
- Exposure can change between streams. Gain restarts the cameras (`use_gain`), which already happens between dots and laser.

## Measure
| Picture | Measure | Used for |
|---|---|---|
| Pose | Dot brightness, contrast, clipped share | Exposure and gain of the dots |
| Laser off | Brightness of every pixel | Noise and limit of every pixel; warning if the room is too bright |
| First swipe, points on the object only (z > 2 mm) | Line brightness: weak 10%, middle, strong 99%; clipped share | Exposure and gain |
| First swipe | Points matched by both cameras, doubtful share, distance to the laser's sheet, jitter along the line | Check that the choice is good |

The pose picture cannot choose the laser exposure: it shows room light, not how the object returns the laser.

## Apply
| Setting | Rule (start values, to be tested) |
|---|---|
| Laser exposure | As long as the movement allows: at most 0.25 mm and 11.5 ms. Shorter only if the strong parts clip at gain 1 |
| Gain | 1 to 4: the strong 99% at about 800 of 1023 |
| Line limit | Per pixel: the larger of 5 x noise and a smallest value |
| Second spot | As now, but it must also be above the limit at its own place |
| `snr_ref` (weight of dim points, 400 counts) | From signal/noise instead of counts, or a change of gain changes the weights |
| Weak and strong parts do not fit one setting | Two exposures: `servo_scan_cycles` is 2, so one sweep for each. No extra time |
| Dots | Contrast high enough, none clipped |

Not automatic: blur (one value for all, 1.5/1.2/1.5 to be checked on white), sweep speed (costs scan time), calibration settings.

## Simulation on saved pictures (experiment log, section 59)
Limit = the larger of 20 and 5 x noise, per pixel. Limit 30 by hand -> from the noise:

| Scan | Points on the object | > 0.25 mm wrong |
|---|---|---|
| Black, 12 ms, gain 4 | 5252 -> 6907 | 3.7 -> 4.4% |
| Black, 14 ms, gain 3 | 4330 -> 5605 | 5.6 -> 5.6% |
| Black, 14 ms, gain 1 | 1868 -> 2918 | 7.5 -> 8.6% |
| White, 6 ms | 2524 -> 2525 | 1.8 -> 1.8% |
| White, 1.5 ms | 3162 -> 3409 | 2.8 -> 3.4% |

- Overexposure is the big danger: white pictures made twice as bright lose 24% of the points, four times 74%. 1.5 and 6 ms are both fine.
- **A white cloth beside a black part misleads the choice**: it counts as object and gives gain 1, the gear alone gives gain 4. One setting does not fit such a scene, so two exposures are needed from the start, not only later.

## Built in 1.1.20: one color per scan
1. Station 1: laser-off pictures, then the one laser pass that finds the object. It passes every angle twice: the first and last quarter with bright pictures (`servo_probe_exposure_us`, gain of the settings), the two in the middle with dark ones (3 ms x gain 1). No extra pass.
2. The brightness of the line on the object (z > 2 mm, camera 0) is taken from the bright pictures, or from the dark ones if more than 1% is clipped there.
3. The brightest 1% is brought to 700 of 1023: exposure up to 11.5 ms, then gain 1 to 4.
4. The whole scan uses these values. Later stations only warn if more than 5% is overexposed.
5. Line limit and second spot: 20 counts and 5 x noise, per pixel, from the laser-off picture of every station.
6. `capture.auto_exposure: false` goes back to the settings.

## Later: several colors in one scan
Not handled now. Black and white parts together, or a white cloth inside the scanned area, give a setting that is too dark for the black part. Ideas, in this order:
1. Two sweeps per station, one bright and one dark (`servo_scan_cycles` is 2, so no extra time); overexposed lines of the bright sweep are dropped.
2. Choose by the weak and the strong part separately, and use two sweeps only if one setting does not fit both.
3. The cloth: leave out what lies below the object.

Also open: weight of dim points from signal/noise instead of `snr_ref` counts; exposure and gain of the dots from the pose picture.

## To check on the scanner
| What | Good if |
|---|---|
| Black part, dark cloth or none | About 11.5 ms, gain 4; more points than by hand |
| White part | About 4 to 6 ms, gain 1; none overexposed |
| Time per picture (log, `find_peaks`) | Still 60 pictures/s |

## Risks
- The first station may not show the brightest side: later stations warn, they do not correct.
- Shiny spots clip at any setting: the brightest 1% is ignored.
- Weak real lines on bright surfaces can fall below the limit. The two white scans lost none.
