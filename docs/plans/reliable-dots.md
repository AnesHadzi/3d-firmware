# Plan: reliable dots, and ICP on the scanner

Started 2026-12-29. Steps 1 and 2 are in firmware 1.1.10.

## What happened
In a gear scan with 45 positions, position 6 was numbered 7 dots (35 degrees) wrong. ICP cannot repair that much. Turned back by 35 degrees it fits its neighbors within about 0.2 mm.

- The disc has 72 dots, 4 of them large and all alike. A view shows about 27 to 35 dots, so only 1 or 2 large ones say which dot is which.
- One picture decides a position. The pictures of that position look fine: both large dots are clear. The search was unlucky on one frame and tracking then kept the wrong number.
- The disc stood 35 degrees from where the motor had turned it. That was only written to the log.

## Measured (saved dot pictures of that scan with camera noise added)
| Search | Wrong | Noticed |
|---|---|---|
| Today | 35 of 3,600 (1%) | 0 |
| Today + repaired dot size check | 35 of 3,600 | 3 |
| Search only within 7.5 degrees of the motor position, motor up to 2 degrees off | 0 of 2,700 | - |

Real scans in the library: 1 wrong of 194 positions. The simulation may be pessimistic: the noise comes on top of the noise already in the pictures.

## Steps
| # | What | Hardware | Status |
|---|---|---|---|
| 1 | A search for the dots counts at once only within 2.5 degrees of the motor position; anywhere else only when 5 in a row say the same (`SearchCheck`). A gear that slips is still handled: the dots win, with a note at the end of the scan | No | Done in 1.1.10 |
| 2 | The scanner makes the mesh, with ICP for a scan with tilted turns, when a scan ends, without a page | No | Done in 1.1.10 |
| 3 | Look at the dots again after every sweep | No | Dropped: time at every position, and it cannot see an object that slides on the disc |
| 4 | Shape check with the probe sweep | No | Open |
| 5 | ICP tries turns of 5 degrees when one position does not fit | No | Open |
| 6 | New disc with an asymmetric dot pattern | Yes | With the next disc |

Replay of step 1 on the saved pictures with noise: 0 wrong of 1,782 with the motor 1.5 degrees off; 0 of 347 with nothing known (start of a scan); 2 of 349 with a gear stuck for a whole step.

## The probe sweep (4)
Before each position the laser sweeps once at a high exposure, only to see where the object is; its points are thrown away. Kept, they give a rough shape that can be compared with the positions before. 5 degrees moves a point 30 mm from the axis by 2.6 mm, far more than the points scatter. It says nothing for round objects, and little when two positions see different sides. So it is a witness, never the only one. The laser line on the disc itself shows height and tilt, not the turn.
Trying several exposures in the probe is a separate topic, but both need the probe's points kept.

## Asymmetric dots (6)
How many dots differ, at the least, between the right numbering and any wrong one:

| Pattern | 24 dots in view | 18 dots in view |
|---|---|---|
| Today, 4 large | 0 (a quarter turn looks the same) | 0 |
| 12 large | 2 | 2 |
| 24 large | 6 | 4 |

Found with a short random search; a longer one can do better. Same two dot sizes, so the detector stays; the table needs a list of large dots instead of "every 18th", and old discs keep working. One example with 24 large dots: 3 4 5 8 11 12 14 20 23 25 26 27 32 36 42 43 49 54 57 59 61 63 65 71.

## ICP
It ran on the scanner after that scan: a mesh takes 30.4 s with ICP and 19.9 s without, and the scan folder changed about 33 s after the scan ended. Up to 1.1.9 the page had to ask for it, so without an open page nothing ran.

Since 1.1.10 the page fits nothing while a scan runs; it builds the mesh of the scanner's own scan itself only if the scanner cannot, or for the Smooth and Fine surfaces. ICP stays in the page for scan files opened from a computer and for the scan of the turned object: sending those to the scanner does not fit, a 45 position scan fills 82% of its 810 MB for scans.

## Watch
`/run` has 810 MB and the last scan used 659 MB with its pictures. A larger scan can fill it.
