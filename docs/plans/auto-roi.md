# Plan: overall scan, then fill the weak places

Updated 2026-12-31. Nothing is built yet. Step 1 decides whether the automatic part is built.

## Goal
1. A quick scan of the whole object.
2. Find the places with too little or bad data.
3. Find the turn and tilt from which the laser and both cameras see them.
4. Scan those, and let the good points replace the bad ones.

No drawing of the part is needed.

## What the simulation says
White gear, real scanner geometry, 15 stations as the quick scan. "Weak" = seen by the laser and both cameras from fewer than 3 stations. The drawing is the judge.

| Scan, gear upright | Weak floors | Weak inner tooth sides |
|---|---|---|
| 15 stations | 68% | 77% |
| 15 + 15 evenly spread | 55% | 66% |
| 15 + 15 chosen from the rough mesh | 52% | 67% |
| 15 + 15 chosen with the drawing (best case) | 38% | 55% |
| 15 + 30 evenly spread | 25% | 50% |
| 15 + 30 chosen from the rough mesh | 24% | 48% |
| 15 + 30 chosen with the drawing (best case) | 9% | 39% |
| Today, 45 stations | 9% | 42% |

- **Choosing from the rough mesh is not better than spreading evenly.** Its valleys are filled, so it shows the wrong free directions. This has to be solved first.
- **Even a perfect choice only equals today's scan in the same time** on this gear upright. The gain has to come from extra stations, or from holding the gear differently.
- 83% of the places more than 0.25 mm wrong are found as weak, but so are 38% of the good ones.

### Tilt
| Tilt, gear upright | Table angles that see a floor | Dots |
|---|---|---|
| -90 | 8%, but only 35 to 41% of the teeth are in the picture | too few |
| -75 to -45 | 0 to 2% | enough |
| -30 to +30 | 5 to 9% | enough |
| +45 | 4% | just enough |
| +60 to +90 | 0% | not seen |

Tilting an upright gear more than 30 degrees does not help. The valleys run along the gear's axis, and tilting does not open them.

### Full range of both axes: a fixed list of poses
Turn and tilt may each use the full 360 degrees; a scan is a list of (turn, tilt). Simulated over all tilts in steps of 15 degrees, disc in the way included, white gear upright, 45 stations. Tilts beyond +-45 were never chosen for the upright gear, also when the dots were not required.

| 45 stations, evenly spread | Weak floors | Weak inner tooth sides | Inner sides never seen |
|---|---|---|---|
| -15, 0, +15 (today) | 10% | 43% | 11% |
| **0, +15, +30** | 4% | 34% | 5% |
| +10, +20, +30 | 3% | 26% | 6% |
| Best list, chosen with the drawing (only +15 and +30) | 4% | 33% | 0% |

- **0, +15, +30 needs no new code**: `scan --tilts 15,30`. It is as good as the best list. Compare it with today's -15, +15 on the real gear first.
- Not checked: the outside of the lower edge, which a negative tilt may see better.
- The dots are lost from about +45 upward and from -90 downward. Poses there need dots on the holder or under the disc.
- Gear on its side, 30 mm over the disc: the choice does use -60 to +45, with a median of 8 views per floor, but 27% of the floors cannot be reached in one holding.

### Choosing poses while scanning, for any object
Simulated on the white gear upright, tilts -30 to +45. 15 real stations first, then 30 more:

| How the 30 are chosen | Weak floors | Weak inner tooth sides |
|---|---|---|
| **Evenly spread at 0, +15, +30** | 17% | 44% |
| Rough mesh, all at once | 24% | 48% |
| Guessed faces of the mesh hide nothing | 26% | 48% |
| The same, looking again after every 5 poses | 30% | 52% |
| The same, also learning which directions worked | 32% | 52% |
| With the drawing (best case) | 9% | 39% |

- No choice without a drawing beat even spreading. A gear is the same all round, so it gains little from a choice. An object with one deep pocket may gain more: not tested.
- With a drawing (STL) the choice does work.
- So: even spreading is the default; chosen poses are only added to it, and are kept in the firmware only if they win on a second, irregular object.

### Gear on its side in a holder
The tilt axis is almost parallel to the line between the cameras. A gear on its side can therefore be turned about its own axis by the tilt. Drawing used for the choice, holder not modelled, centre 30 mm over the disc, tilt within +-45:

| Scan | Views per floor (median) | Weak floors | Floors never seen |
|---|---|---|---|
| Today, 45 upright | 4 | 9% | 0% |
| 15 upright + 30 on its side | 6 | 19% | 13% |

Many floors get more views, but one holding reaches only 76% of them. A second holding, with the gear turned about its own axis, is needed for the rest (not simulated).

### What this cannot fix
More views fill holes. They do not remove the error of the wide line: a virtual scan with today's line still has floors 0.12 mm too high.

## Dropping bad points
| Rule | Status |
|---|---|
| Distance to the laser sheet 0.1 mm instead of 0.3, with the sheet's small tilt fitted per picture | Tested on saved scans: wrong points 12.0 to 6.1% (white), 6.5 to 5.0% (black). The mesh hardly changes |
| Drop points where the mesh says that one camera or the laser is blocked | Not tested. About half of the wrong white points are in rows hidden from one camera |
| Where 3 or more stations have a clear view, drop the points of the others | Not tested. This is what makes the second scan replace the first and not average with it |

Never drop the only points of a place: keep them and mark the place as weak.

## Steps
| # | What | Scanner needed | Done when |
|---|---|---|---|
| 0 | Scan the white gear with tilts 0, +15, +30, same settings as the last -15, 0, +15 scan | Yes | Fewer holes and weak places than that scan, or not |
| 1 | Better choice of positions, on saved scans. Try: the valley's open direction from its surface; the directions that already gave good points; choosing again after every 5 stations | No | 15 + 30 leaves at most 15% weak floors (even: 25%, best case: 9%), white and black. If not: evenly spread stations stay, and only steps 2, 3 and 5 are built |
| 2 | The two untested drop rules, on saved scans | No | Fewer wrong points, no new holes, floors closer to the drawing |
| 3 | `scanner scan --stations FILE`: a list of turn, tilt and sweep range | Yes | Every position within 1 degree, scan and mesh as today |
| 4 | Weak places and choice of positions in C++, then `scanner scan --auto-roi` with a time limit | Yes | Better than today's 45 stations in the same time, black and white gear |
| 5 | Holder: the gear on its side, two holdings, joined into one mesh | Yes | Joined within 0.05 mm, floors better than upright |
| 6 | Web page: **Full** or **Overall + detail**, weak places in red | Yes | Tried in the page |

## Holder
- Holds the gear by its bore, its axis level and parallel to the tilt axis at turn 0, centre about 30 mm over the disc.
- Can be turned by a known angle about the gear's axis for the second holding.
- Thin and matt black, and must not cover the dots. The gear must not move when the arm tilts.

## Safety
- The safe range stays at `motor.tilt_min_deg` and `tilt_max_deg` (now +-30). +-45 only after a check by hand that nothing touches, and a new turntable calibration, which covers the whole range.
- Dots not seen at a position: it is left out with a note.
- If the choice of positions fails, the overall scan and its mesh are kept. Stop keeps the points so far.
- An object that slides over 0.3 mm: the detail scan does not start.

## Open
- Every number here comes from one white gear and its drawing. Black, and other shapes, come in step 1.
- Simulation: `scan-library/experiments-20261231/tools/line_poseplan.py` (needs the scratch data of that session).
