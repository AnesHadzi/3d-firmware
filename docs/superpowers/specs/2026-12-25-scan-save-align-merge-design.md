# Save a scan, align its stations, merge a flipped scan

Date: 2026-12-25. Status: draft, for review.

## Goal

A complete mesh of an object from one scanner without a tilt axis: scan it, turn it upside down, scan it
again, merge the two, download the mesh. All processing runs in the browser. Scans are kept as files on
the user's computer.

Not in scope: laser peak tuning (waits for the 450 nm laser), a tilt axis, texture, `app/` (lab tool only).

## The one idea

A scan is a list of stations. A station has its points, its two camera positions and one rigid transform.
Every feature below only changes transforms. The points are never edited, so each step can be switched
off and compared. The mesh (TSDF, already in `web/mesh.js`) reads the transformed points and cameras.

## Part 1: save, open, export

**Scan file.** The scanner's `scan.ply`, byte for byte, plus one header line:
`comment scanner {json}` with `version`, `rig` (stereo R, T and axis R, t), `step_deg` and per station
`first_frame, frames, theta_deg, tilt_x_deg, tilt_y_deg, shift_x_mm, shift_y_mm, shift_z_mm`.
It stays a normal PLY that other programs open.

- **Save scan**: downloads the current scan as that file.
- **Open scan**: loads such a file into the point and mesh views. A new scan replaces it.
- **Download STL**: binary STL of the mesh on screen.
- Server change: `/api/scan/rig` also returns `step_deg`.

## Part 2: align stations (two checkboxes)

The motor angle (station 1's angle minus `step_deg` per station) is always the starting point.

| Dots | ICP | Station transform |
|---|---|---|
| off | off | motor angle and calibrated axis |
| on | off | dot pose (default) |
| off | on | motor, then ICP |
| on | on | dot pose, then ICP |

- ICP is point-to-plane, on points thinned to about 0.5 mm, each station against the others, repeated
  until it stops moving. It runs in a worker.
- **Against sliding:** each station is held to its starting pose by a weak pull, so a direction the shape
  does not fix (along a flat face, around a round object) stays where it started.
- The pull is separate for shift and turn (found on the saved scans): the shift is held about 700 times harder.
  With one strength for both, either the crept plate is not corrected or the box grows by 0.6 mm. Without the
  dots the starting shift is itself off, so it is held more weakly; a box then comes out about 0.5 mm wide.
- The raw points are never changed. Dots/ICP, the second scan and the filters (disc cut, stray points, loose specks) make the
  **processed** cloud; the point view shows it or the raw one, and the mesh is built from it.
- A small table shows per station how far it moved from the motor angle, in degrees and mm. Dots and
  motor differing by more than 0.5 deg is marked.

## Part 3: merge a flipped scan

1. Open (or just scan) A, then **Add scan** B (the object turned upside down). No points are clicked.
2. B is flipped and tried at every 5 deg about the vertical axis, with outline and height matched.
3. ICP fits the best tries. The height stays at the value from the two measured tops: upright sides say nothing
   about height.
4. All good fits are offered, best first (**Next match**): a shape that looks the same from several sides fits
   several ways. The page shows the remaining gap and warns of a weak match.
5. The disc is cut off both (**Disc cut** height), and one mesh is built from both.

The two scans must share surface (the sides), and the object must be turned fully upside down, not laid on its
side. Thin flat objects (the 4 mm plate) do not match.

## Quarter turns (scanner program)

The dot numbering is known up to a quarter turn. The disc's off-center offset decides it for the first station
only; the others follow the motor's step from it. A disc more than 3 mm off its calibrated distance from the
axis means that the turntable moved: the scan stops and asks for a turntable calibration.

## Order and checks

Each part ships as its own app update and is useful alone.

| Part | Checked by |
|---|---|
| 1 | a saved file opens to the same points and the same mesh; STL opens with the right size |
| 2 | saved plate scan `run1-0278`: the plate's turn (up to 3.7 deg) is recovered within 0.3 deg. Saved box scan `run1-0280`: widths stay within 0.1 mm of the dot poses |
| 3 | a box scanned both ways: one closed mesh, sizes against calipers |

The node tests in `tests/web/` cover parts 1 and 2 and the fit of part 3 without a browser.

## Open risks

- ICP takes about 25 s in the browser on a Mac for 2 million points; a slow computer takes longer.
- The pull is tuned on two objects only (a flat plate and a box).
- Symmetric objects can merge the wrong way round; **Next match** decides it.
- Part 3 is tested only on artificial pairs (one scan split in two); a real pair is still to be scanned.
