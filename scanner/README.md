# scanner: device program for the Pi 5

C++20 command-line program (`/usr/bin/scanner` in the image). It captures hardware-triggered stereo pairs from two IMX296 cameras, calibrates the cameras and the turntable, scans an object with a laser line that a servo sweeps over it, and builds the point cloud and the mesh. A web page runs it all. Units: mm for 3D, pixels for images, us for exposure, ns for timestamps. Frames are 10-bit values (0-1023) in uint16, full sensor 1456x1088. Frames are never rotated: the cameras are mounted landscape and the laser line is vertical in the image. The rig frame is the cam0 camera frame; stereo extrinsics follow OpenCV: `X_cam1 = R * X_cam0 + T`.

## Module map (`src/`)
| Folder | Role |
|---|---|
| `common/` | `Config` (strict: unknown keys are an error, keys of earlier versions are ignored), `Image16`, errors, small helpers (`util.hpp`), version |
| `io/` | PWM trigger (sysfs), GPIO pins (libgpiod), trigger-mode kernel parameter, fake pulse source |
| `camera/` | `Camera` interface, libcamera backend (raw R16), fake camera for tests |
| `stereo/` | `Pairer`: matches frames of the two cameras by timestamp |
| `capture/` | `CaptureController`: snapshot, calibration pair, stream; every exit path turns laser and LED off and stops the PWM. The live preview |
| `storage/` | The folder of a camera calibration's pictures, 16-bit PNG I/O, config snapshot for `session.json` |
| `laser/` | Sub-pixel laser peak finder (thresholds in 10-bit units) |
| `calib/` | ChArUco detection, camera and stereo calibration, `calib.json` I/O |
| `geometry/` | Rays, triangulation, PLY writer and reader |
| `profile/` | From the laser peaks of a picture pair to 3D points: partner search, stray points and line ends dropped, the sheet of the swept laser (`laser_axis.hpp`) |
| `mesh/` | The mesh of a finished scan (`scanner mesh`) |
| `cad/` | CAD (STEP) of round parts from that mesh: `scanner-cad` measures it and compares the result with the mesh, `scanner-solid` builds the solid with OpenCASCADE (LGPL 2.1 with exception, used as shared libraries). Installed in `/usr/lib/scanner`; `POST /api/scan/cad` runs it, `GET /files/cad.step` and `/files/cad.bin` are the results |
| `turntable/` | Turntable pose from the white bevel dots (dot detector, 6-DoF pose solve, tracker, one-turn calibration); the scan moves its points into the turntable's frame with it |
| `cli/` | Subcommands, signal handling, hardware setup |
| `web/` | HTTP server for the web UI, owner lock, job runner, stored folders, network setup (nmcli) |

## Build and test
Everything runs in a container.

    docker/build.sh image                        # build the toolchain image
    docker/build.sh build                        # compile (arm64)
    docker/build.sh test                         # run all tests; add ctest args, e.g. -R Cli
    docker/build.sh package                      # dist/scanner_<version>_arm64.deb

`BUILD_DIR=<name>` selects the build directory (default `build`).

## Commands
`scanner [--config PATH] <command>`; the default config is `/etc/scanner/scanner.json`.

| Command | What it does |
|---|---|
| `status` | Cameras, trigger mode, PWM (chip, channel state, `export` writable by this user), GPIO, disk, calibration. Read-only. Missing calibration is WARN only |
| `off` | Laser and LED GPIOs low, PWM channel disabled if it is exported and enabled. Needs no cameras and does not touch `trigger_mode`. **If the laser is on after a crash, run `scanner off`** |
| `servo <angle\|off>` | Laser servo on hardware PWM at `io.servo_pwm_hz` pulses per second (100; 50..333, above 50 only for a digital servo rated for it: an analog one can jitter or overheat). Wiring: signal to GPIO12 (header pin 32), ground to pin 34 (or any ground), servo power from a separate 5 V supply with its ground tied to the Pi ground (a stalled servo can brown out the Pi). The pin is switched to PWM at run time (`pinctrl set 12 a0`, no overlay or reboot) and the angle maps linearly to a pulse: `io.servo_pulse_min_us` at 0 deg to `io.servo_pulse_max_us` at `io.servo_range_deg` (defaults 600 / 2400 us / 180 deg; set them to what your servo accepts without hitting its end stops). The pulses keep running after the command exits, so the servo holds; `servo off` stops them and releases the pin. Channels: GPIO12 = 0, GPIO13 = 1, GPIO19 = 3 (GPIO18 = 2 is the camera trigger). **Laser sweep in `scan`** (`io.servo_sweep`, default true; set false for a fixed-laser scan): after the first snapshot the servo goes to `io.servo_center_deg` (73) and then moves as a triangle wave `+- io.servo_sweep_amp_deg` (15 deg) with one full cycle in `io.servo_sweep_period_s` (10.12 s), updated every frame. With a pose, each scan first makes a **probe**: one cycle over that full range (the whole disc at tilt 0), from the center and back to it, at `io.servo_probe_exposure_us` (16000; 0 turns it off), saving no points; the laser stays on from the probe into the scan (without a probe the first second after the laser goes on is dropped). The sweep is then limited to the angles where at least 20 points were more than 2 mm above the disc, plus 2 deg on each side and always including the center, at the same speed, so a narrow object takes less time; a station of the full scan sweeps that range `io.servo_scan_cycles` (3) times; if nothing is seen (a part flatter than 2 mm) the full range is swept. On Stop, error or end of the scan the laser goes off and the servo glides back to center (20 deg/s), and stays there. Every sweep starts and ends at the center, so the laser never jumps. Without a servo (no PWM chip) the scan prints a warning and the laser stands still |
| `snapshot [--exp-us N] [--gain G] [--laser] [--led] [--out DIR]` | One pair as `DIR/snapshot_cam0.png` and `snapshot_cam1.png` (default `DIR` `/tmp/scanner`), 8-bit (value >> 2), sensor orientation (the cameras are mounted landscape), plus stats on stdout |
| `preview [--exp-us N] [--gain G] [--dir DIR] [--save-dir DIR]` | Live views for the web UI's Preview page (shown when `web.bench` is true in `scanner.json`; off in shipped scanners), started by the server as a job, up to 15 fps. Keeps `DIR/cam0.jpg`, `cam1.jpg` (half size; full-scale pixels red when `mark_clipped` is set) and `stats.json` (sharpness, mean, p99, pair Δt) up to date in `DIR` (default `/run/scanner/preview`); reads exposure, gain and a save counter from `DIR/control.json`; saves full-resolution 16-bit pairs to `--save-dir` (default `<sessions_dir>/../frames`). Laser and LED stay off. Needs the trigger wired. Stops about 15 s after the page stops fetching views |
| `calib-pair --session DIR` | One picture pair of the calibration board (laser off) into `DIR` (made if it is not there) |
| `calibrate DIR` | Camera calibration from the pairs in `DIR` into `calib.json`. The turntable calibration must be done again after it |
| `check-calib` | Are the cameras and the turntable still calibrated? Needs no calibration board and changes nothing. (1) Camera calibration: `calibrate` keeps the board corners it used and what it measured with them (`calib/board_corners.json`: size error, px between the cameras); the same corners with `calib.json` as it is now must give the same numbers (0.01), else the file was changed. Old pictures cannot show a camera that moved. (2) Cameras moved: the dots say how far camera 1 has turned since the turntable calibration; warming up gives up to 0.07 deg, above 0.09 it has moved. (3) Turntable: lean within 1 deg, center within 1 mm, height within 1.5 mm, dots within 0.8 px (`calib/turntable_check.json`). Every first `pose` and the first position of a scan do the same look |
| `turntable-calib` | With the motor board the motor turns the empty disc once (10 deg/s); without it, turn it by hand (slowly, about 10 deg/s): every dot's position and the rotation axis are fitted and stored in `calib.json` (`turntable`). Laser off, `turntable.exposure_us` and `turntable.gain`. Needs the camera calibration; redo it after the cameras move (a new `calibrate` drops it). The cameras turn a little against each other while the scanner warms up; the calibration finds that turn from the dots and reports it, but does not change the camera calibration (over 0.09 deg the web page shows **Requires calibration**, over 0.5 deg it refuses: run the camera calibration). Prints the turn, the dots seen and the rms every second; stops after `turntable.calib_min_turn_deg`. The arm must be level: this position becomes home. It also reports the turntable play, then measures the standing disc 20 times (`noise:`), and with a motor board loosens the tilt gear (the arm swings 15 deg both ways, twice; the dots then check that it is still level and correct it), turns the disc 90 deg twice and at each tilts the arm over the whole safe range (`motor.tilt_min_deg` to `tilt_max_deg`, each end and half of it, in big moves) to fit the tilt axis (`tilt axis:` with the largest dot error; every angle in `tilt_calib.csv` next to `calib.json`; not kept if the arm does not turn about one rigid axis). The dots measure every angle, so the arm need not get exactly where it was sent. The axis is a line, so a scan may then use any angle in the range. It stops tilting if a move turns the arm less than half of what was asked. **The arm moves: nothing may be in its way**. After a Stop in this part, press Home before calibrating again |
| `scan [--out DIR] [--pose FILE]` | **The full scan** (the web Scan button when the motor board is connected): opens the cameras once, then at every station of one turn: pose from the dots (laser off; all six values, so the disc may turn, lean or shift any way; looked for where the motors should have put it), `scan-pose` for `io.servo_scan_cycles` servo sweep cycles (3; the probe first, then the range with the object), turn `motor.step_deg`. Ends where it started. Stops at the first failure; points so far are kept |
| `pose [--out FILE]` | Pose of the disc standing still (laser off) |
| `scan` with tilt | `--tilts 20,-15` (web: **Tilt angles**; default `motor.scan_tilts_deg`; at most 4 angles of 5 deg or more in the safe range, same sign as **Tilt**; `0`: level only): the full scan makes one more turn per angle, with the same `360 / motor.step_deg` stations and `motor.tilt_scan_cycles` (1) sweep cycles each. The arm tilts and the turn goes about the tilted axis. Needs the tilt axis from `turntable-calib`. At the start the arm swings 15 deg both ways, twice, to loosen the gear. The dots measure the arm: after that it is brought to level if it is more than 1 deg off; the angle of a tilted turn need only be about right (within a quarter of it, at most 5 deg; 1 deg at the ends of the safe range), because the dots give the real one; what is further off is corrected twice, then the scan goes on at the angle reached. If the dots are not visible at an angle, that angle is left out; if the arm turns less than half of what was asked, or the wrong way, it goes back and the scan ends with what it has (`scan: NOTE`). Fix the object to the disc |
| `tilt --home` | (A turntable calibration sets the step count to 0; a scan sets it to the angle the dots show.) Returns the tilt to level: the dots say how far the disc is from where the turntable calibration was made, and the motor corrects it (counted steps first, if the dots are out of view). The web UI has **Home**, and runs it after a scan with tilt, also a stopped one |
| `tilt <deg> [--ratio N] [--speed DEG_S]` | Tilts by `deg` (second motor, **Y** socket) through a `motor.tilt_ratio`:1 gearbox at `motor.tilt_deg_per_s` (30; at most 1.5 motor turns per second). The motor is off afterwards, and after `tilt --home` and the calibration: an arm that is not balanced can sink, and the step count is then wrong until **Home**. During a scan with tilt angles it holds the arm until the Home that follows. By the step count the arm stays within `motor.tilt_min_deg` to `tilt_max_deg`; there is no end switch. On the web: **Tilt** next to Pose |
| `move <deg>` | Turns the disc (SKR Pico on USB, `/dev/scanner-motor`). First installs `/usr/share/scanner/pico/main.py` on the board if its `VERSION` differs (`scan` does the same). Stop sends `STOP` to the board |
| `scan-pose --bench` | Trigger test, no processing: starts the pulses, prints the kernel PWM values (period, duty_cycle, polarity, enable), then reads both cameras for 6 s and reports frames, fps and the gaps between sensor timestamps per camera (gaps of 1, 2, 3 periods = pulses not turned into frames), and how many cam0 frames have a cam1 frame of the same pulse |
| `mesh --out FILE [--scan DIR] [--cut MM] [--align] [--keep-reflections] [--poisson] [--size MM] [--threads N]` | The mesh of a finished scan (`DIR/scan.ply`, `DIR/poses.csv`, `calib.json`), needs no cameras: with `--align` the stations fitted to each other by the shape of the object (ICP, the method of `web/align.js`; the first turn of the disc stays where the dots put it), reflections, disc, stray and dim points dropped, then the Realistic mesh (`src/mesh`, C++ only, the method of `web/mesh.js`), or with `--poisson` the Clean one: screened Poisson through all points (`src/mesh/poisson.cpp`, `third_party/poisson`), cut back to within 0.4 mm of a point. `--size` 0.1 to 0.4 sets the size of the triangles (usual: 0.2, Clean 0.27). Uses 4 cores, about 3 s for 2 M points and 6 s for 6 M on a Pi 5 at 1.5 GHz; refuses when memory is short. The file (layout in `web/device_mesh.js`) holds the mesh, how `--align` moved each station, and one bit per point: kept or not. The web server runs it for `POST /api/scan/mesh {cut, reflections, align, poisson, size}` and answers with the file; the page asks for it when a scan has ended and builds the mesh itself for Dots off, an added or opened scan, the Smooth and Fine styles, or when the scanner could not (Clean is then built as Realistic) |
| `scan-pose [--out DIR] [--pose FILE] [--max-points N] [--line-test S]` | Scan at one pose until stopped (Ctrl-C, SIGTERM, the web Stop button) or until 16 M points (RAM). It takes one pair with the laser off, which proves that both cameras deliver and checks the frame size against the calibration, then switches the laser on; the first second of it is not recorded. Every picture pair is triangulated and its points are appended to `DIR/scan.ply` (default `/run/scanner/scan`: RAM, nothing goes to the SD card). With `--pose` (from `scanner pose --out`) the points go into the turntable's frame, so a point of the object keeps its coordinates when the disc turns, and only points inside the crop cylinder are kept; without it they stay in the rig frame. Points are white: the cameras are mono. `DIR/poses.csv` has one line per frame with the pose it was placed with, `DIR/scan.json` the stats (every 2 s and at the end). `--line-test S`: S seconds on a flat target that does not move, writes `line_test.json` (noise of the peaks per row) |

Exit codes:

| Code | Meaning |
|---|---|
| 0 | OK |
| 1 | Hardware, capture or I/O error; a FAIL line in `status`; `off` could not switch everything off |
| 2 | Command line error (CLI11) |
| 3 | `scanner.json` missing or invalid |
| 4 | `calibrate` failed (the report is still written), or another calibration error |
| 5 | No `calib.json`, or no turntable calibration in it where one is needed |

A process killed by SIGINT, SIGTERM, SIGHUP or SIGQUIT first switches laser, LED and PWM off and then dies by that signal (exit status 128 + signal in the shell). SIGPIPE is ignored, so a closed output pipe ends the command with an error and the normal cleanup. Only SIGKILL (or a power loss) can leave the laser on: run `scanner off`. From boot, the firmware drives GPIO 23 and 24 low (`gpio=23,24=op,dl` in `config.txt`).

## Permissions and installed files
`scanner` runs as user `scanner` without sudo. The user is in groups `video` (cameras), `gpio` (GPIO chip and PWM sysfs). The .deb installs:

| File | Purpose |
|---|---|
| `/usr/bin/scanner` | The program |
| `/etc/scanner/scanner.json` | Config (conffile) |
| `/usr/lib/scanner/hw_check.sh` | On-device hardware checklist; run as `scanner`, not root (it refuses uid 0); output goes to a new `mktemp -d` directory (or `OUT=`) |
| `/etc/udev/rules.d/99-scanner-pwm.rules` | Gives group `gpio` write access to `/sys/class/pwm/pwmchipN` and the exported `pwmN/` (conffile). Raspberry Pi OS's `/usr/lib/udev/rules.d/99-com.rules` already has the same rule; this is a fallback |
| `/usr/lib/systemd/system/scanner-web.service` | Web UI and API: `scanner serve --port 80` as user `scanner` (port 80 via `CAP_NET_BIND_SERVICE`), enabled by the postinst |
| `/usr/share/scanner/web/` | Web UI static files (`web/` without `dev/`); three.js comes from the `libjs-three` package at `/usr/share/javascript/three`, served as `/three` |
| `/usr/lib/tmpfiles.d/scanner.conf` | Creates `/var/lib/scanner`, `sessions/` and `calib/` (0775, owner `scanner`) at boot if they are missing. The image's stage also creates them at build time |

udev changes the group of `pwmN/` a moment after the export, so the first `start` after boot retries permission errors for up to 1 s.

## Web UI
Scan page: **Scan** runs `scan`; without the motor board, `pose` then `scan-pose` until Stop. **Pose** turns the disc one step (debug). A full scan, the camera calibration and the turntable calibration run to their end when the page is closed or goes silent: open the page again to see or stop them. While it runs the page shows the time so far and, from station 3 on, about how long it still takes. Without the motor board a scan has no end of its own, so it stops about 10 s after the page is gone, and so does every other job.

A scan is held in RAM (`/run`, which the web service enlarges to 1.5 GB; pictures are left out when less than 120 MB of it is free) until the next one starts or the scanner is switched off: **Save scan** puts it on your computer, **Open scan** shows it again.

The server gives the page `GET /files/scan.ply` (the scan so far), `GET /files/poses.csv[?from=BYTE]`, `GET /api/scan/stream[?from=N]` (raw 32-byte vertex records as they are produced; ends with the scan), `GET /api/scan/rig` (camera and turntable-axis transforms from `calib.json`) and `POST /api/scan/mesh` (the mesh; a full scan gets its own when it ends, with the usual settings, and it is kept in `/run/scanner/scan/mesh.bin`). All routes are in `src/web/server.cpp`. When `scanner.json` cannot be read, the page still opens, with the default settings, and shows what is wrong.

Open `http://scanner3d.local/` from a phone or laptop on the same network. The server is the systemd service `scanner-web` (`systemctl status scanner-web`, `journalctl -u scanner-web`). The postinst runs `systemd-tmpfiles --create` (so `/run/scanner` exists before the next boot) and enables the service; the power buttons run `sudo -n systemctl reboot|poweroff` (the image's user has passwordless sudo).

The **Network** tab has a LAN panel and a Wi-Fi panel. It shows their state and sets up Wi-Fi: country, scan, connect, forget a saved network. It runs `sudo -n nmcli` and `sudo -n raspi-config nonint get_wifi_country|do_wifi_country` (`src/web/network.cpp`), never through a shell; SSID and password are checked first (SSID 1-32 bytes, password 8-63 characters or 64 hex digits) and passed as separate arguments. Profiles are saved by NetworkManager and survive a reboot (not a reflash). The password is an `nmcli` argument, so it shows in the process list for the second the command runs. Endpoints (owner only): `GET /api/network`, `GET /api/wifi/scan`, `POST /api/wifi/connect {ssid, password}`, `POST /api/wifi/forget {name}`, `POST /api/wifi/country {code}`.

The **Settings** tab holds scanner items only (no SSH or OS controls: the product disables SSH):
- **Scanner name**: `POST /api/scanner/name {name}` runs `sudo -n hostnamectl set-hostname`, rewrites the `127.0.1.1` line of `/etc/hosts` and restarts `avahi-daemon`, so the scanner answers at `<name>.local`. The server accepts the new name in the Host header at once and the old one until it restarts.
- **Storage**: `GET /api/storage` gives disk total and free and the size of every stored folder (pictures of camera calibrations, scans of versions before 1.0.0), largest first; delete uses `DELETE /api/projects/<name>`.
- **Updates**: see below.

## App updates (Settings -> Updates)
Only the `scanner` package is updated from the browser, never the OS (full A/B system updates come later).

- **Update file** `scanner-<version>.update`: a tar of exactly `manifest.txt` (`format=1`, `package=scanner`, `version`, `arch=arm64`, `sha256` of the package), `manifest.sig` (Ed25519 signature of `manifest.txt`) and `scanner.deb`.
- **Keys**: `docker/build.sh keygen` once creates the private key in `.keys/update-signing.pem` (gitignored; back it up, every scanner in the field only accepts files signed with it) and `config/update-key.pem` (public, committed, installed as `/usr/share/scanner/update-key.pem`).
- **Make an update**: bump `project(... VERSION ...)` in `CMakeLists.txt`, then `docker/build.sh update` builds the package and writes `dist/scanner-<version>.update`.
- **On the scanner**: `POST /api/update` (raw file body, up to 64 MiB; every other body is limited to 64 KiB) stores the file in `/var/lib/scanner/updates/`, runs `/usr/lib/scanner/scanner-update verify` as user `scanner` (signature, checksum, package name, and an offline `apt-get -s` dependency check: an update that needs packages the image lacks is refused), then starts `scanner-update install` as root. The same or an older version is accepted too (the web server always passes `--allow-older`; the tool alone refuses a version that is not newer). It starts the install with `sudo -n systemd-run --unit=scanner-update`, so it outlives the restart of `scanner-web`. The install verifies a private copy again, runs `dpkg --force-confold -i` (a changed `/etc/scanner/scanner.json` is kept, never a prompt that aborts the install), and writes `result.json` and `update.log`; `GET /api/update` shows the version, whether it is installing, the last result and the log. Calibration, stored folders, `scanner.json` and Wi-Fi are kept.
- A scanner running a version before 0.2.0 has no updater: flash a new image once.

To try the page without hardware, run `scanner serve --port 8099 --web-root <web> --three-root <three.js> --config <a copy of scanner.json>` in the build container, with a scan in `/run/scanner/scan`.

## Config keys (`config/scanner.json`, installed as `/etc/scanner/scanner.json`)
An update keeps the file on the scanner. The defaults below are the shipped file's.

| Key | Default | Meaning |
|---|---|---|
| `motor.device`, `step_deg`, `firmware` | `/dev/scanner-motor`, 24, `/usr/share/scanner/pico/main.py` | Motor board: serial device, turn between the stations of `scan` (below 45; 24 = 15 stations), firmware installed on the board |
| `motor.tilt_ratio`, `tilt_deg_per_s` | 16, 30 | Gear and speed of the tilt arm |
| `motor.tilt_min_deg`, `tilt_max_deg` | -30, 30 | The safe range of the arm: no command leaves it, and the tilt calibration covers it. Check by hand that nothing touches before widening it |
| `motor.scan_tilts_deg`, `tilt_scan_cycles` | none, 1 | `scan`: one more turn at each of these tilts if the scan names none itself, with this many sweeps per station |
| `capture.auto_exposure` | true | `scan`, `scan-pose`: exposure and gain of the laser pictures are chosen at the first station and kept for the whole scan. The first laser pass, which finds the object, sees every angle twice, in bright and in dark pictures; the brightest 1% of the line on the object comes to about 700 of 1023, first with a longer exposure (up to 11.5 ms), then with more gain (1 to 4). Made for an object of one color: a white cloth or part inside the crop, beside a black one, makes the choice too dark. Needs `peaks.laser_off_threshold` above 0 and the probe (`io.servo_probe_exposure_us`); false, or too little seen: `capture.exposure_us` and `gain`. The values are in `scan.json` |
| `capture.exposure_us` | 4000 | Exposure for scan and snapshot. The dots and the calibration board have their own (`turntable.exposure_us`, `capture.calib_exposure_us`) |
| `capture.calib_exposure_us` | 10000 | Exposure for the calibration board pairs only (`calib_pair`); the board is static and dark at 2 ms. Must be below the frame period minus 100 us |
| `capture.gain` | 1.0 | Analogue gain for scan, snapshot and preview |
| `capture.calib_gain` | 4.0 | Analogue gain for the pictures of the calibration board |
| `capture.fps` | 60 | Trigger rate. The IMX296 accepts a pulse about every 16.6 ms at full frame (60 fps); above that it takes every second pulse. Each camera converts its frames on its own thread, so 60 fps is reached with both cameras |
| `capture.pair_tolerance_us` | 1000 | Max timestamp difference of a pair |
| `capture.frame_timeout_ms` | 2000 | Per-camera frame timeout |
| `capture.led_for_calib` | false | LED on during calib pairs |
| `capture.min_free_gb` | 1.0 | Refuse to capture below this free space |
| `capture.save_lines`, `lines_dir` | false, `/var/lib/scanner/laser_lines` | `scan`, `scan-pose`: also keep the camera's pixels around the laser line of every picture, `station_NNNNNN.bin` (format: `src/storage/line_strips.hpp`), so that the line can be searched again on a computer. For one scan: `--save-lines`, or **Save all laser lines** on the web page (shown with `web.bench`). On the disk, about 1 GB for 45 stations; the scan's folder has the link `laser_lines`. The empty disc and noise are left out. The next scan that saves lines replaces them. Below `min_free_gb` no more are saved; the scan goes on |
| `capture.sessions_dir` | `/var/lib/scanner/sessions` | Pictures of the camera calibrations |
| `capture.calib_dir` | `/var/lib/scanner/calib` | Calibration output |
| `capture.libcamera_config` | `/etc/scanner/libcamera-timeout.yaml` | libcamera pipeline config |
| `io.pwm_sysfs` | `/sys/class/pwm` | PWM sysfs root |
| `io.pwm_device_suffix` | `1f00098000.pwm` | Suffix of the PWM chip's device link |
| `io.pwm_channel` | 2 | PWM channel (GPIO18) |
| `io.gpio_chip_label` | `pinctrl-rp1` | GPIO chip, found by label |
| `io.laser_gpio` / `io.led_gpio` | 23 / 24 | Laser gate and LED pins |
| `io.trigger_mode_param` | `/sys/module/imx296/parameters/trigger_mode` | Kernel parameter for external trigger |
| `io.cam0_id_match` / `io.cam1_id_match` | `i2c@88000` / `i2c@80000` | Camera id substrings |
| `io.servo_*` | see `servo` above | The laser's servo: pin, pulse, sweep, probe, sweeps per station |
| `board.cols` / `board.rows` | 8 / 11 | ChArUco squares |
| `board.square_x_mm` / `board.square_y_mm` | 15.04 / 15.04 | Square size. Measure your print: the size of every scan follows it |
| `board.marker_ratio` | 0.75 | Marker to square ratio |
| `board.dictionary` | `DICT_4X4_1000` | ArUco dictionary |
| `board.legacy_pattern` | false | OpenCV legacy ChArUco layout |
| `limits.max_cam_rms_px` / `limits.max_stereo_rms_px` | 0.3 / 0.5 | RMS limits |
| `limits.axis_angle_deg` / `limits.axis_angle_tol_deg` | 24 / 5 | Expected angle between camera axes and tolerance |
| `limits.min_coverage` | 0.75 | Minimum image coverage of the board poses |
| `limits.min_corners` | 12 | Minimum ChArUco corners per image |
| `limits.min_images_per_cam` / `limits.min_pairs` | 10 / 8 | Minimum usable images |
| `limits.outlier_factor` | 3.0 | Outlier rejection factor |
| `peaks.threshold` | 120 | Peak threshold (10-bit units, black level of about 60 included). Used where the room light is not taken away |
| `peaks.laser_off_threshold` | 20 | Scan: at every station the mean of 8 pictures with the laser off, at the scan's own exposure and gain, is taken away from each laser picture, and a line must stand this many counts above it, and 5 times the noise, which grows with the light at that place (75 counts on a white cloth at gain 4). A second bright spot in the row counts only above that too. Finds dim lines (thin slit, dark parts) and measures the line without the light under it. 0 = off: `peaks.threshold` on the picture as it is. The picture is kept in `laser_off/` of the scan |
| `peaks.min_contrast` | 2.0 | Minimum peak contrast |
| `peaks.second_peak_ratio` / `peaks.split_radius` / `peaks.far_peak_ratio` | 0.5 / 40 / 0.8 | Split-line detection |
| `peaks.max_asymmetry` / `peaks.asym_slack` | 2.0 / 0.15 | Lopsided-peak rejection |
| `peaks.max_run` | 40 | Maximum width of a peak run |
| `peaks.method` | `steger` | Sub-pixel method: `centroid`, `gauss3` (log-parabola on 3 pixels), `auto` (gauss3 for lines thinner than `auto_fwhm`, else centroid), `steger` (ridge of the smoothed picture, across the line whatever its slant; best on dim or speckled lines). With `tail_level` above 0 the first three are not used for the position, only `steger` is |
| (scan, fixed) | 2 | A peak needs 2 of the 8 lines around it with their peak in the same place (`PeakParams::line_support`): glitter and noise are dropped, and a line that lost its peak to a speck is searched again between its neighbors |
| `peaks.steger_sigma` | 1.5 | Smoothing of `steger` across the laser line in pixels (0.8..8): more takes out more speckle, but takes in the light beside the line, which fills narrow valleys |
| `peaks.steger_along` | 1.2 | Smoothing of `steger` along the laser line in pixels (0.5..8, 0 = none, null = the same as `steger_sigma`): more takes out more speckle and rounds the edges that cross the line |
| `peaks.line_pieces` | 0 (off) | Takes the laser's grain (zigzag) out of the line and keeps steps and corners: with `steger` every picture row is measured alone, then straight pieces of 2 x this + 1 rows, reaching ahead, centred and behind, are laid over it and mixed by how well they fit. 2..4: 4 is smoother but blunts details under 9 rows. `steger_along` and `smooth_px` are then not used. 0 = off, also when the setting is missing |
| `peaks.auto_fwhm` | 4.0 | FWHM for the automatic window |
| `peaks.sat_level` / `peaks.sat_max_fwhm` | 1023 / null | Saturation handling |
| `peaks.tail_level` / `peaks.smooth_px` | 0.15 / 1.5 | Line center: centroid of everything above background + `tail_level` of the peak (0 = use `method` instead), after a Gaussian smoothing of this sigma over neighboring lines (0 = none) |
| `profile.max_gap_mm` | 0.15 | Partners are found by the epipolar geometry alone; a pair whose rays pass further apart than this is dropped (`wide_gap` in the stats) |
| `profile.line_neighbors` / `line_radius_mm` | 2 / 0.8 | Scan: a point is kept only if this many other points of the same laser line are within this distance, which drops floating points before they are stored or sent (0 = off) |
| `profile.sheet_reject_mm` | 0.3 | Scan with the servo: the laser's light is a flat sheet turning around one fixed axis, so every picture has one laser plane, found from its points. A pair of peaks further from it than this is dropped (a reflection; counted as `off_sheet`), nearer ones weigh less with the distance: 1 / (1 + (distance / 0.06 mm)^2). The axis is learned from the first station scanned after a calibration, made better with the following stations, and kept in `calib/laser_axis.json`; when the pictures stop fitting it (a bump) it is not used and learned again. 0 = off |
| `profile.line_trim` | 2 | Scan: this many points are dropped at each end of every piece of a laser line (a piece ends where image rows are missing or the next point is further than `line_radius_mm`): edge noise sits there. Counted as `trimmed` in the stats (0 = off) |
| `profile.snr_ref` | 400 | Scan: a peak dimmer than this many counts (10-bit, raw) counts with (peak / this)^2 of its weight, so the points of a dark surface (blue cover, black plastic) are kept but weigh less in the cloud and the mesh; 0 = all peaks equal. Set `peaks.threshold` low (120) to detect dark surfaces at all |
| `profile.doubtful_weight` | 0.25 | Scan: a line the peak finder calls Split or Lopsided is not dropped but kept at this share of its weight (a pair of two doubtful peaks counts 0.25 x 0.25); 0 = drop them as before. The weight reaches the browser, where it counts in the cloud and the mesh |
| `peaks.reject_saturated` | false | Drop thin lines that reach `sat_level` (false: keep them, centered by the half-height edges) |
| `peaks.roi_margin_px` | 100 | The laser is searched on the turntable: between the left and right edge of the disc in the picture and down to its lowest edge, each widened by this many pixels. Nothing is cut above, since the object reaches up in the picture. 0 = the whole picture |
| `profile.line_axis` | `rows` | Search direction across the laser line: `rows` = one peak per image row, for a laser line that is vertical in the image (cameras mounted landscape) |
| `profile.match_radius_px` | 3.0 | Cross-camera match radius |
| `turntable.enabled` | true | Use the turntable pose in `scan` when `calib.json` has a turntable calibration |
| `turntable.dots`, `index_every` | 72, 18 | Dots on the bevel; every 18th is the larger index dot (at 0, 90, 180, 270 deg) |
| `turntable.ring_radius_mm`, `ring_z_mm` | 87.5, -2.5 | CAD ring of the dot centers (z below the top plane); only the start of the calibration, which then fits every dot |
| `turntable.dot_radius_mm`, `index_radius_mm`, `bevel_deg` | 2.0, 2.75, 45 | Dot sizes and the bevel's normal elevation: predicts the blob size and where its centroid lands |
| `turntable.min_contrast` | 4 | Counts a dot must rise above its surroundings, measured on a smoothed copy (on the rig without a lamp: about 5 at 2 ms, 30 at 10 ms) |
| `turntable.min_dots` | 8 | Dots over both cameras needed for a pose |
| `turntable.motion_margin_px` | 16 | Search window beyond the dot's own size: how far the pose prediction may be off |
| `turntable.sigma_px` | 0.15 | Assumed noise of a dot center (weights and uncertainty) |
| `turntable.drop_disc_mm` | 0.8 | A scan keeps no points lower than this over the disc: they are the disc itself (it measures up to 0.5 mm) and only fill the memory, most of all with a long exposure; 0 = keep them. An object thinner than this is lost: put it on something |
| `turntable.crop_radius_mm`, `crop_z_min_mm`, `crop_z_max_mm` | 100, -1, 250 | A scan keeps only points inside this cylinder over the disc (turntable frame: z = 0 at the disc top, radius from the axis) |
| `turntable.disc_radius_mm` | 90 | Radius of the disc (diameter 180), for the laser search (`peaks.roi_margin_px`) |
| `turntable.exposure_us`, `gain` | 16000, 8.0 | Exposure and gain for the dots (pose and `turntable-calib`): they need light |
| `turntable.calib_min_turn_deg`, `calib_max_seconds` | 340, 180 | `turntable-calib` ends after this turn or this time |
| `turntable.pose_frames`, `pose_still_deg`, `pose_still_mm`, `pose_timeout_s` | 30, 0.1, 0.2, 60 | `pose`: frames averaged once the disc is still (first and second half agree within this turn and shift), and the time it waits for that |
| `turntable.pose_min_arc_deg` | 90 | A pose needs dots over at least this much of the ring; dots bunched on one side fix the tilt badly. `pose` prints the number of different dots and their arc |
| `web.bench` | true | The Preview page: live views for focusing |

## File formats
### Calibration pictures
`/var/lib/scanner/sessions/calib-<YYYYMMDD-HHMMSS>/`, one folder per camera calibration.

    session.json                 name, created, software_version, config snapshot, camera_ids
    NNNN_calib_0/
        cam0.png, cam1.png       16-bit grayscale PNG, values 0-1023, sensor orientation
        pair.json                t_cam0_ns, t_cam1_ns, dt_us, seq_cam0, seq_cam1, exposure_us, gain, fps
        corners.json             the board corners found in both pictures

### calib.json
`/var/lib/scanner/calib/calib.json`. A new calibration moves the previous file to `calib_<timestamp>.json`; each `calibrate` run writes its report (`calib_report.txt`, plus overlays) to `calib/<timestamp>/`.
- `version, created, software_version`
- `board`: `rows, cols, square_x_mm, square_y_mm, marker_ratio, dict, legacy_pattern`
- `cam0`, `cam1`: `K` (3x3), `dist`, `size`, `rms`
- `stereo`: `R`, `T` (mm), `rms`, `baseline_mm`, `axis_angle_deg`; only the camera calibration writes them (up to 1.1.22 `turntable-calib` turned them by what the dots said, which made sizes 0.14 to 0.27 % too large)
- `turntable`: the dots' positions, the rotation axis and the tilt axis from `turntable-calib`; `cam1_turn` (rad): how far the dots said camera 1 had turned since the camera calibration, reported only. Above 0.09 deg the web page shows **Requires calibration**

### scan.ply
Binary little-endian, vertex properties `float x, y, z` (mm), `float weight`, `uchar source` (always 2: seen by both cameras), `uint frame` (the line of `poses.csv`), `float u, v` (pixel of the point in cam0), `uchar red, green, blue`. It is valid after every append, so a stopped scan still opens.

### scan.json
`points, two_cam, wide_gap, unmatched, stray, off_sheet, trimmed, gap_mean_mm` (null if not finite), `reasons_cam0` and `reasons_cam1` (counts of `Ok, NoLaser, Split, Lopsided, TooWide, Saturated`), `elapsed_ms`.

## Turntable pose (`src/turntable/`)
- **Dots.** `refine_blob` finds one dot in a window: background = median of the window border, blob = pixels connected to the brightest spot above half its height, centroid weighted by height (1/50 px on a clean dot). `detect_all` finds every dot in the image on a quarter-size copy (about 1 ms) and is used only to find the turntable (start, or after the dots were lost).
- **Pose.** `solve_pose` fits the 6 pose parameters of the turntable in the rig frame to the dot centers of both cameras (Levenberg-Marquardt, Huber weights, a rejection pass). The prediction of a blob is the centroid of the dot's projected rim, not its projected center: a dot seen at a slant has a centroid off its center by a fraction of a pixel. About 0.5 ms for 60 dots; in synthetic tests 0.003 deg and 0.004 mm.
- **The dots never correct the cameras.** What the cameras are is measured with the calibration board only. When the dots fit each camera but not both, there is no pose and the message says that a camera has moved (`TrackParams::name_turned_cameras`). With a pose, `fit_station` (`camera_drift.hpp`) also measures how far camera 1 seems to have turned; that is printed and written to `DIR/cameras.csv`, nothing else. Above 0.09 deg (`kCamsMovedDeg`; warming up gives up to 0.07) it is noted in `<calib_dir>/cameras_moved.json`, and the web page asks for a new calibration.
- **Tracking.** Windows are placed at the predicted dot positions (the last pose moved on at the last speed) so a frame costs about 1 ms for both cameras on top of the laser peaks. The windows of cam1 run on the cam1 worker thread. A blob must have the predicted size (this also tells the large index dots from the others).
- **Finding the turntable.** Blobs of the two cameras are paired by their ray distance, a circle of the known radius is fitted to the 3D points (RANSAC), then every dot position is tried as dot 0 and the one whose predicted dots (and sizes) fit the blobs best wins. The turn is known up to the 90 deg of the index dots; `turn_deg` is counted from the lock.
- **Calibration.** `TurntableCalibrator` tracks one hand-turned revolution with the CAD table, then alternates (a) every dot fitted from all its sightings with the poses fixed, (b) the table put into its own frame (z = ring normal, origin on the ring center, x through dot 0), (c) the poses fitted again. The mean axis and the wobble around it come from the poses. In synthetic tests the dots end up 0.02 mm from the truth (the CAD table was 0.3 mm off) at 0.06 px rms.
- **Lost lock.** The four index dots are alike, so a search alone knows the table only up to a quarter turn. `acquire()` takes the quarter turn from the disc's offset where that is set (station 1 of a scan), and otherwise the one nearest to the expected angle (the motor's step from the station before; after a lost lock the last angle moved on at the last speed; the disc must be within 45 deg of it), whatever the quarter turns score, and the turn counter goes on in the same table frame; the first frames after it are predicted with the speed from before. A scan that turns the disc faster than about 2.5 deg a frame (75 deg/s at 30 fps) loses the lock and prints a warning.
- **Web UI report.** `calib-pair` writes `corners.json` (the board corners found in both images) into every pose folder; `GET /api/calib/coverage` gathers them per camera (4 x 4 cells, the points, corners per pose); `calibrate` writes `calib_report.json` next to `calib_report.txt` (also for a failed run), served by `GET /api/calib/report`. The Calibration page shows both, and the turntable panel the dot sightings, the dot error and the wobble.
- **Frame of the points.** `pose` is rig <- turntable; the scan writes `pose^-1 * X`. `AxisPose` splits the pose against the calibrated axis into the turn about it, the tilt of the disc against it and the sideways shift (`poses.csv`).
