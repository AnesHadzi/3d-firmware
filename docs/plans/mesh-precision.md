# Plan: a more precise mesh

Started 2026-12-29, firmware 1.1.9. Goal: use the many points of tilted scans for a more precise mesh, without tuning for the current laser: a 450 nm laser will replace it.

## Status
| # | What | Depends on the laser | Status |
|---|---|---|---|
| 1 | Voting filter: false points between gear teeth | Hardly | Done in 1.1.9 |
| 2 | Square-root weights in the mesh | Little | Done in 1.1.9 |
| 3 | Same scan of the gear with the 450 nm laser | - | When the laser is in |
| 4 | Line width measured above the background, dim-point limit set again | Yes | After 3 |
| 5 | Brightness limits, line smoothing, exposure | Yes | After 3 |
| 6 | Weight by distance or focus | Yes | After 3, only if a measurement asks for it |
| 7 | "Detailed" mesh choice (0.2 mm grid) for dense scans | No | Open |
| 8 | False points left deep between the teeth | Partly | Open |
| 9 | Arm drops when the tilt motor is off, the step count is then wrong until Home | No | Open |

## What was found
Scan `gear-tilt` in the scan library: 45 stations (level, +15, -15 degrees), 10.3 M points, 787 per mm2 after the filters, no slip.

**False points.** 12.6% of the points on the teeth of the center gear are false, 1.9% on the flat plate. They lie in the gaps between the teeth. In the one laser picture looked at closely they are on a bright, clean line, so light going from one tooth to the next is the likely cause (not proven; the gear is white and matt, not shiny metal). The old filter kept every point with a point of another station within 0.5 mm; with 45 stations false points nearly always have one.

**Precision, mesh against the scan's own points** (not against a caliper), 1.1.8: flat areas 10 um typical, 90% within 32 um; edges 29 um, 90% within 85 um. Single points scatter about 40 um.

**Line width** (146 pictures of `ring-slipped`). The unit is pixels, 1 px is about 0.14 mm on the object. The weight of a point is brightness x doubt x 1/width^2.
- Too strong: lines up to about 6.5 px wide are as precise as thin ones. Over all pictures 1/width^0.6 would be fair.
- Measured wrong on dim lines: half height is taken from zero, not from the background of about 67 counts. At a peak of 120-160 counts the width comes out 135% too large, at 400-700 13%.

**Distance.** At equal weight and angle, scatter goes from 32 um at 247 mm to 30 um at 235 mm. The closest points are the worst (39 um at 197-219 mm, 29 um at 235-249 mm): they have lower weights, perhaps because they are out of focus (not checked). No distance weight for now.

## 1. Voting filter (1.1.9)
Part of Remove reflections, in `src/mesh/reflect.cpp` and `web/reflect.js`. Every camera of the other stations looks at the place of a point: it sees the surface there (within 0.25 mm), looks through it at something at least 0.35 mm further away, or cannot tell. The point goes when more cameras look through than see it, and at least 4 do (more on scans of over 30 stations: 2 of 15 of the station count, 6 for 45). Four is more than one station has: false points of one station must not cut holes in a good side.

## 2. Square-root weights (1.1.9)
`src/mesh/surface.cpp`, `web/mesh.js`: the mesh uses the root of a point's weight, so 1/width^2 acts as 1/width. The weights in `scan.ply` are not changed, so old scans gain too.

## Result of 1 and 2
Scanner code, stations fitted to each other (ICP) on the scans with 45 stations:

| Scan | Sharp folds (noise) before | after | Points dropped more |
|---|---|---|---|
| gear-tilt | 60,518 | 31,294 | 3.8% |
| ring-slipped | 8,162 | 4,403 | 0.02% |
| hook-dark | 15,732 | 9,434 | 0.01% |
| latest-0247 | 26,722 | 21,906 | 0.13% |

Scan library check (page code, no ICP): points the mesh does not fit went down on all 9 scans (gear-tilt 0.719 to 0.046%, gear-old 0.318 to 0.190%); good surface lost and holes hardly changed (largest: 1 mm2 of holes on gear-tilt).

## When the 450 nm laser is in
1. If the cameras have a color filter, it must let 450 nm through.
2. Safety glasses rated for 450 nm. Glasses for a red laser usually do not block blue.
3. Set the focus again (blue light focuses at a slightly different distance), then calibrate the cameras, the turntable and the laser again.
4. Set the exposure on a bright and on a dark object.
5. Scan the same gear with the settings of `gear-tilt` (3 sweeps, level and +-15 degrees), and a block with a sharp metal edge. Save both in the scan library.
6. Compare with `gear-tilt`: line width and scatter, share of false points, precision of flat areas and edges, scatter against distance. Then do steps 4 to 6 of the table.

What to expect (not measured): a thinner line with less speckle, much better on plastic, skin and wax. Light between the teeth stays.

## Open steps
- **Line width (4).** Take half height from the line's background (`src/laser/peaks.cpp`, golden test data change too). Dim points then weigh more, so the dim-point limit (0.0005 in `filter.cpp` and `web/filter.js`) must be set again on dark scans. That is why it waits.
- **Detailed mesh (7).** On `gear-tilt` a 0.2 mm grid brings edges from 29 to 23 um, but has 4.6 times the triangles and rougher flat areas (1.3 instead of 0.5 degrees). On `ring-slipped` 0.3 mm opened holes. A choice, not the default.
- **False points left (8).** Look at them in the laser pictures. The gear is white and matt already, so matting spray may change little here; it is worth it on shiny or dark parts. A lower laser exposure is the first thing to try.

## Rules
- Judge on scans with many points; always give points and points per mm2.
- Every change runs on the whole scan library, old against new.
- Prefer geometry to brightness: it survives a change of laser.
