# Scanner web UI

Plain HTML/CSS/JS ES modules, no build step. Served by `scanner serve` at `/`
(installed to `/usr/share/scanner/web`); three.js r111 comes from Debian
`libjs-three` at `/three/`.

- `index.html`, `app.css`: layout and styling
- `app.js`: views, dialogs, status handling
- `api.js`: fetch wrapper (`X-Client-Id`), 1 s status poll
- `viewer.js`: three.js point-cloud view (OrbitControls, PLYLoader)
- `dev/mock_api.py`: stdlib mock of the HTTP API, not installed

## Run against the mock

Get three.js r111 once (Debian package `libjs-three`, copy `usr/share/javascript/three`
somewhere), then:

    python3 web/dev/mock_api.py --three-root /path/to/three [--port 8080]

Open http://127.0.0.1:8080/. A second tab or browser shows "Scanner already in
use" (the owner lock expires after 10 s without requests).
