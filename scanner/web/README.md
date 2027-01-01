# Scanner web UI

Plain HTML/CSS/JS ES modules, no build step. Served by `scanner serve` at `/`
(installed to `/usr/share/scanner/web`); three.js r111 comes from Debian
`libjs-three` at `/three/`.

- `index.html`, `app.css`: layout and styling
- `app.js`: views, dialogs, status handling
- `api.js`: fetch wrapper (`X-Client-Id`), 1 s status poll
- `viewer.js`: three.js view of the cloud (shaded by depth) and the mesh. White points have no color of their own and are drawn in `POINT_COLOR`; points of any other color keep it
- `scanfile.js`: the saved scan file (scan.ply plus rig and station poses in its header) and STL export
- `align.js`: where each station's points go (the Dots and ICP checkboxes), runs in the mesh worker. By default Dots is on and ICP is Auto: on for a scan with tilted turns, when it has ended (the scanner does it with the mesh, `src/mesh/align.cpp`, the same numbers); a level scan keeps the measured station poses
- `moved.js`: from the ICP corrections, whether the object slid on the disc (3 stations in a row more than 0.4° or 0.5 mm off the first turn) and from which position; says so when the shape is too round or flat to show it
- `merge.js`: a second scan of the object turned over, matched and fitted to the first
- `device_mesh.js`: reads the mesh the scanner built (`scanner mesh`); with the default settings the page asks the scanner, else `mesh_worker.js` builds it here
- `cad.js`: reads the CAD the scanner made of its mesh (`src/cad`); only for a mesh the scanner built
- `mesh.js`: the mesh from the processed cloud; the Mesh size box changes the size of the triangles (empty: the usual one); the Mesh choice is Realistic (0.2 mm cells where there are points enough, 0.4 mm between sparse lines, flat faces cleaned), Smooth (0.4 mm cells, lightly smoothed) or Fine (0.25 mm cells)
- `filter.js`: drops the disc, stray points, dim points away from the bright ones (the glow past the end of a line) and loose specks; its result is the processed cloud that is shown and meshed
- `reflect.js`: with Remove reflections on (the default), drops points no other station saw within 0.5 mm and another looked through, then points that more cameras of other stations look through than see (4 at least)
- `live.js`: while a scan runs, fits each finished station to the ones before it
- `filter_worker.js`: runs the live alignment and the filters while a scan runs
- `cloud.js`, `status.js`: small parts of `app.js` without the page, so that they can be tested

Tests: `node tests/web/<name>_check.mjs` from the `scanner` folder.

**Still calibrated?** `/api/status` carries `calib.camera_check` (the calibration on its own board pictures, null when an older version made it), `calib.cameras_moved` (the dots: a camera has turned) and `calib.turntable_check` (the dots: the disc). **Check calibration** (`POST /api/calib/check`) measures the dots, and so does every scan's first position. `notCalibrated()` in `status.js` turns them into one text each: the chip says **Requires calibration**, a banner says what is not calibrated, and **Scan** asks first. Nothing is corrected.
