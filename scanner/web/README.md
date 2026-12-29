# Scanner web UI

Plain HTML/CSS/JS ES modules, no build step. Served by `scanner serve` at `/`
(installed to `/usr/share/scanner/web`); three.js r111 comes from Debian
`libjs-three` at `/three/`.

- `index.html`, `app.css`: layout and styling
- `app.js`: views, dialogs, status handling
- `api.js`: fetch wrapper (`X-Client-Id`), 1 s status poll
- `viewer.js`: three.js view of the cloud (shaded by depth) and the mesh. White points have no color of their own and are drawn in `POINT_COLOR`; points of any other color keep it
- `scanfile.js`: the saved scan file (scan.ply plus rig and station poses in its header) and STL export
- `align.js`: where each station's points go (the Dots and ICP checkboxes), runs in the mesh worker. By default Dots is on and ICP off: the points stay where the measured station poses put them, and the processed view only drops the disc and stray points
- `merge.js`: a second scan of the object turned over, matched and fitted to the first
- `mesh.js`: the mesh from the processed cloud; the Mesh choice is Realistic (0.2 mm cells where there are points enough, 0.4 mm between sparse lines, flat faces cleaned), Smooth (0.4 mm cells, lightly smoothed) or Fine (0.25 mm cells)
- `filter.js`: drops the disc, stray points, dim points away from the bright ones (the glow past the end of a line) and loose specks; its result is the processed cloud that is shown and meshed
- `fill.js`: with Fill lines on, adds points between neighboring laser lines that lie on one surface, in blue (processed cloud only)
- `reflect.js`: with Remove reflections on (the default), drops points no other station saw within 0.5 mm and another looked through
- `live.js`: while a scan runs, fits each finished station to the ones before it
- `filter_worker.js`: runs the live alignment and the filters while a scan runs
- `dev/mock_api.py`: stdlib mock of the HTTP API, not installed

## Run against the mock

Get three.js r111 once (Debian package `libjs-three`, copy `usr/share/javascript/three`
somewhere), then:

    python3 web/dev/mock_api.py --three-root /path/to/three [--port 8080]

Open http://127.0.0.1:8080/. A second tab or browser shows "Scanner already in
use" (the owner lock expires after 10 s without requests).
