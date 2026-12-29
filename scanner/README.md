# scanner: device program for the Pi 5

C++20 command-line program (`/usr/bin/scanner` in the image). It captures hardware-triggered stereo pairs from two IMX296 cameras, calibrates the rig, fits the laser plane and writes laser-line profiles as point clouds. Units: mm for 3D, pixels for images, us for exposure, ns for timestamps. Frames are 10-bit values (0-1023) in uint16, full sensor 1456x1088. Frames are never rotated: the cameras are mounted landscape and the laser line is vertical in the image. The rig frame is the cam0 camera frame; stereo extrinsics follow OpenCV: `X_cam1 = R * X_cam0 + T`.

## Module map (`src/`)
| Folder | Role |
|---|---|
| `common/` | `Config` (strict: unknown keys are an error), `Image16`, errors, version |
| `io/` | PWM trigger (sysfs), GPIO pins (libgpiod), trigger-mode kernel parameter, fake pulse source |
| `camera/` | `Camera` interface, libcamera backend (raw R16), fake camera for tests |
| `stereo/` | `Pairer`: matches frames of the two cameras by timestamp |
| `capture/` | `CaptureController`: snapshot, calib pair, stop set; every exit path turns laser and LED off and stops the PWM |
| `storage/` | Sessions on disk, 16-bit PNG I/O, config snapshot for `session.json` |
| `laser/` | Sub-pixel laser peak finder (thresholds in 10-bit units) |
| `calib/` | ChArUco detection, camera and stereo calibration, laser plane fit, `calib.json` I/O |
| `geometry/` | Rays, triangulation, plane, PLY writer and reader |
| `profile/` | Per-stop profile from laser-on minus laser-off pairs |
| `turntable/` | Turntable pose from the white bevel dots (dot detector, 6-DoF pose solve, tracker, one-turn calibration); the scan moves its points into the turntable's frame with it |
| `cli/` | Subcommands, signal handling, hardware setup |
| `web/` | HTTP server for the web UI, owner lock, job runner, projects, network setup (nmcli) |

## Build and test
Everything runs in a container.

    docker/build.sh image                        # build the toolchain image
    docker/build.sh build                        # compile (arm64)
    docker/build.sh test                         # run all tests; add ctest args, e.g. -R Cli
    docker/build.sh package                      # dist/scanner_<version>_arm64.deb

`BUILD_DIR=<name>` selects the build directory (default `build`).

## Commands
`scanner [--config PATH] [--verbose] <command>`; the default config is `/etc/scanner/scanner.json`.

| Command | What it does |
|---|---|
| `status` | Cameras, trigger mode, PWM (chip, channel state, `export` writable by this user), GPIO, disk, calibration. Read-only. Missing calibration is WARN only |
| `off` | Laser and LED GPIOs low, PWM channel disabled if it is exported and enabled. Needs no cameras and does not touch `trigger_mode`. **If the laser is on after a crash, run `scanner off`** |
| `servo <angle\|off>` | Laser servo on hardware PWM at `io.servo_pwm_hz` pulses per second (50; 50..333, above 50 only for a digital servo rated for it: an analog one can jitter or overheat). Wiring: signal to GPIO12 (header pin 32), ground to pin 34 (or any ground), servo power from a separate 5 V supply with its ground tied to the Pi ground (a stalled servo can brown out the Pi). The pin is switched to PWM at run time (`pinctrl set 12 a0`, no overlay or reboot) and the angle maps linearly to a pulse: `io.servo_pulse_min_us` at 0 deg to `io.servo_pulse_max_us` at `io.servo_range_deg` (defaults 600 / 2400 us / 180 deg; set them to what your servo accepts without hitting its end stops). The pulses keep running after the command exits, so the servo holds; `servo off` stops them and releases the pin. Channels: GPIO12 = 0, GPIO13 = 1, GPIO19 = 3 (GPIO18 = 2 is the camera trigger). **Laser sweep in `scan`** (`io.servo_sweep`, default true; set false for a fixed-laser scan): after the first snapshot the servo goes to `io.servo_center_deg` (30) and then moves as a triangle wave `+- io.servo_sweep_amp_deg` (10 deg) with one full cycle in `io.servo_sweep_period_s` (4 s), updated every frame; the scan then runs in swept-laser mode (no plane, two-camera points only, `profile.swept_laser` is forced on). With a pose, each scan first makes a **probe**: one pass over that full range (the whole disc at tilt 0) at `io.servo_probe_exposure_us` (16000; 0 turns it off), saving no points; the laser stays on from the probe into the scan (without a probe the first second after the laser goes on is dropped). The sweep is then limited to the angles where at least 20 points were more than 2 mm above the disc, plus 2 deg on each side, at the same speed, so a narrow object takes less time; a station of the full scan sweeps that range `io.servo_scan_cycles` (3) times; if nothing is seen (a part flatter than 2 mm) the full range is swept. On Stop, error or end of the scan the laser goes off and the servo returns to center, and stays there. Without a servo (no PWM chip) the scan prints a warning and runs as before |
| `snapshot [--exp-us N] [--gain G] [--laser] [--led] [--out DIR]` | One pair as `DIR/snapshot_cam0.png` and `snapshot_cam1.png` (default `DIR` `/tmp/scanner`), 8-bit (value >> 2), sensor orientation (the cameras are mounted landscape), plus stats on stdout |
| `preview [--exp-us N] [--gain G] [--dir DIR] [--save-dir DIR]` | Live views for the web UI's Preview page (shown when `web.bench` is true in `scanner.json`; off in shipped scanners), started by the server as a job, up to 15 fps. Keeps `DIR/cam0.jpg`, `cam1.jpg` (half size; full-scale pixels red when `mark_clipped` is set) and `stats.json` (sharpness, mean, p99, pair Δt) up to date in `DIR` (default `/run/scanner/preview`); reads exposure, gain and a save counter from `DIR/control.json`; saves full-resolution 16-bit pairs to `--save-dir` (default `<sessions_dir>/../frames`). Laser and LED stay off. Needs the trigger wired. Stops about 15 s after the page stops fetching views |
| `session new <name>` / `session list` | Create and select a session / list them (`*` = current) |
| `calib-pair` | One calibration pair (laser off) into the current session |
| `stop-set --step K [--n N]` | N laser-on, N laser-off and N LED pairs for stop K |
| `calibrate <session>` | Stereo calibration into `calib.json` (laser plane cleared) |
| `fit-plane <session>` | Laser plane from the session's stop-sets, added to `calib.json` |
| `turntable-calib` | With the motor board the motor turns the empty disc once (10 deg/s); without it, turn it by hand (slowly, about 10 deg/s): every dot's position and the rotation axis are fitted and stored in `calib.json` (`turntable`). Laser off, `turntable.exposure_us` and `turntable.gain`. Needs the camera calibration; redo it after the cameras move (a new `calibrate` drops it). The cameras turn a little against each other while the scanner warms up; the calibration fits that turn too and corrects `stereo` in `calib.json` by it (over 0.5 deg it refuses: run the camera calibration). Prints the turn, the dots seen and the rms every second; stops after `turntable.calib_min_turn_deg`. The arm must be level: this position becomes home. It also reports the turntable play, then measures the standing disc 20 times (`noise:`), and with a motor board and `motor.scan_tilts_deg` set, turns the disc 90 deg twice and at each tilts the arm within those angles (never further, never to a side the scan does not go) to fit the tilt axis (`tilt axis:` with the largest dot error; not kept if the arm did not move as asked). **The arm moves: nothing may be in its way**. After a Stop in this part, press Home before calibrating again |
| `scan [--out DIR] [--pose FILE]` | **The full scan** (the web Scan button when the motor board is connected): opens the cameras once, then at every station of one turn: pose from the dots (laser off; all six values, so the disc may turn, lean or shift any way; looked for where the motors should have put it), `scan-pose` for `io.servo_scan_cycles` servo sweep cycles (3; the probe first, then the range with the object), turn `motor.step_deg`. Ends where it started. Stops at the first failure; points so far are kept |
| `pose [--out FILE] [--hold]` | Pose of the disc standing still (laser off) |
| `scan` with tilt | With `motor.scan_tilts_deg` (for example `[15, 30]`; at most 4 angles, -45..45, same sign as **Tilt**) the full scan makes one more turn per angle, with the same `360 / motor.step_deg` stations and `motor.tilt_scan_cycles` (1) sweep cycles each. The arm tilts and the turn goes about the tilted axis. The arm must be level when the scan starts; fix the object to the disc |
| `tilt --home` | (A turntable calibration, and the start of a scan with tilt, set the step count to 0.) Returns the tilt to level: the dots say how far the disc is from where the turntable calibration was made, and the motor corrects it (counted steps first, if the dots are out of view). The web UI has **Home**, and runs it after every scan, also a stopped one |
| `tilt <deg> [--ratio N] [--speed DEG_S]` | Tilts by `deg` (second motor, **Y** socket) through a `motor.tilt_ratio`:1 gearbox at `motor.tilt_deg_per_s` (10; at most one motor turn per second). The motor keeps holding the arm afterwards, also after `move` and `scan`; a power cycle or a firmware update releases it. No end limits. On the web: **Tilt** next to Pose |
| `move <deg>` | Turns the disc (SKR Pico on USB, `/dev/scanner-motor`). First installs `/usr/share/scanner/pico/main.py` on the board if its `VERSION` differs (`scan` does the same). Stop sends `STOP` to the board |
| `scan-pose --bench` | Trigger test, no processing: starts the pulses, prints the kernel PWM values (period, duty_cycle, polarity, enable), then reads both cameras for 6 s and reports frames, fps and the gaps between sensor timestamps per camera (gaps of 1, 2, 3 periods = pulses not turned into frames), and how many cam0 frames have a cam1 frame of the same pulse |
| `scan-pose [--out DIR] [--pose FILE] [--append]` | Scan at one pose until stopped (the laser goes on, points are recorded 1 s later) (SIGTERM/Ctrl-C, the web Stop button): every stereo pair is triangulated in the rig frame and appended to `DIR/scan.ply` (default `/run/scanner/scan`: RAM, nothing on the SD card; no filtering; the laser is switched on after the first snapshot and stays on until the scan ends, also on Stop, error and signals; the LED is not used). Before the sweep it takes one snapshot pair (laser off) that proves both cameras deliver and checks the frame size against the calibration; every point is written white (`red green blue` 255: the cameras are mono, an RGB camera is expected later, `capture.rgb_camera`, off). `DIR/scan.json` holds the stats (every 2 s and at the end). Needs `calib.json`; without a laser plane only two-camera points. The web server serves it as `GET /files/scan.ply` (snapshot) and `GET /api/scan/stream[?from=N]` (raw 32-byte vertex records as they are produced, ends with the scan job). With a turntable calibration in `calib.json` (and `turntable.enabled`) every frame also measures the turntable pose from the bevel dots and the points are written in the turntable's frame (x y z of the PLY and of `/api/scan/stream`): a point on the part keeps its coordinates while the disc turns, wobbles or tilts. A frame whose pose was not found has no points (counted). `DIR/poses.csv` has one line per frame (flushed every frame, so a Stop loses none) (turn, tilt, shift, rms, dots), `DIR/turntable.json` the totals. The web server also serves `GET /files/poses.csv` and `GET /api/scan/rig` (the stereo and turntable-axis transforms from `calib.json`): with them the browser works out where the cameras were for each point and builds the mesh when the scan ends (`web/mesh.js`, in a worker: TSDF + surface nets, two-camera points only). The disc must not turn faster than about 2.5 deg per frame (60 deg/s at 30 fps): the dots are 5 deg apart and a faster turn can be mistaken for the neighbor dot (`frames_too_fast` counts it). Without the calibration the points stay in the rig frame and a warning is printed |
| `profile <session> [--step K]` | Profiles per stop. Works without a laser plane (before `fit-plane`): then only two-camera points, with a warning |

Exit codes:

| Code | Meaning |
|---|---|
| 0 | OK |
| 1 | Hardware, capture or I/O error; a FAIL line in `status`; `off` could not switch everything off; no `laser_on` pairs for `fit-plane` / `profile` |
| 2 | Command line error (CLI11) |
| 3 | `scanner.json` missing or invalid |
| 4 | `calibrate` or `fit-plane` failed (report still written), or another calibration error |
| 5 | `calib.json` missing (`fit-plane`, `profile`) |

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
Scan page: **Scan** runs `scan`; without the motor board, `pose` then `scan-pose` until Stop. **Pose** turns the disc one step (debug).

Open `http://scanner3d.local/` from a phone or laptop on the same network. The server is the systemd service `scanner-web` (`systemctl status scanner-web`, `journalctl -u scanner-web`). The postinst runs `systemd-tmpfiles --create` (so `/run/scanner` exists before the next boot) and enables the service; the power buttons run `sudo -n systemctl reboot|poweroff` (the image's user has passwordless sudo).

The **Network** tab has a LAN panel and a Wi-Fi panel. It shows their state and sets up Wi-Fi: country, scan, connect, forget a saved network. It runs `sudo -n nmcli` and `sudo -n raspi-config nonint get_wifi_country|do_wifi_country` (`src/web/network.cpp`), never through a shell; SSID and password are checked first (SSID 1-32 bytes, password 8-63 characters or 64 hex digits) and passed as separate arguments. Profiles are saved by NetworkManager and survive a reboot (not a reflash). The password is an `nmcli` argument, so it shows in the process list for the second the command runs. Endpoints (owner only): `GET /api/network`, `GET /api/wifi/scan`, `POST /api/wifi/connect {ssid, password}`, `POST /api/wifi/forget {name}`, `POST /api/wifi/country {code}`.

The **Settings** tab holds scanner items only (no SSH or OS controls: the product disables SSH):
- **Scanner name**: `POST /api/scanner/name {name}` runs `sudo -n hostnamectl set-hostname`, rewrites the `127.0.1.1` line of `/etc/hosts` and restarts `avahi-daemon`, so the scanner answers at `<name>.local`. The server accepts the new name in the Host header at once and the old one until it restarts.
- **Storage**: `GET /api/storage` gives disk total and free and every project's size, largest first; delete uses `DELETE /api/projects/<name>`.
- **Updates**: see below.
- The last scan mode, object finish and export format are remembered by the scanner (`/var/lib/scanner/settings.json`, `GET`/`POST /api/settings`), so every browser starts with the last choice.

## App updates (Settings -> Updates)
Only the `scanner` package is updated from the browser, never the OS (full A/B system updates come later).

- **Update file** `scanner-<version>.update`: a tar of exactly `manifest.txt` (`format=1`, `package=scanner`, `version`, `arch=arm64`, `sha256` of the package), `manifest.sig` (Ed25519 signature of `manifest.txt`) and `scanner.deb`.
- **Keys**: `docker/build.sh keygen` once creates the private key in `.keys/update-signing.pem` (gitignored; back it up, every scanner in the field only accepts files signed with it) and `config/update-key.pem` (public, committed, installed as `/usr/share/scanner/update-key.pem`).
- **Make an update**: bump `project(... VERSION ...)` in `CMakeLists.txt`, then `docker/build.sh update` builds the package and writes `dist/scanner-<version>.update`.
- **On the scanner**: `POST /api/update` (raw file body, up to 64 MiB; every other body is limited to 64 KiB) stores the file in `/var/lib/scanner/updates/`, runs `/usr/lib/scanner/scanner-update verify` as user `scanner` (signature, checksum, package name, and an offline `apt-get -s` dependency check: an update that needs packages the image lacks is refused), then starts `scanner-update install` as root. The same or an older version is accepted too (the web server always passes `--allow-older`; the tool alone refuses a version that is not newer). It starts the install with `sudo -n systemd-run --unit=scanner-update`, so it outlives the restart of `scanner-web`. The install verifies a private copy again, runs `dpkg --force-confold -i` (a changed `/etc/scanner/scanner.json` is kept, never a prompt that aborts the install), and writes `result.json` and `update.log`; `GET /api/update` shows the version, whether it is installing, the last result and the log. Projects, calibration, settings and Wi-Fi are kept.
- A scanner running a version before 0.2.0 has no updater: flash a new image once.

To run the UI on a Mac without hardware, use the mock API (stdlib Python, canned data, fake running job):

    python3 web/dev/mock_api.py --three-root <dir containing build/three.module.js and examples/jsm>

and open the printed URL. See `web/README.md`.

## Config keys (`config/scanner.json`, installed as `/etc/scanner/scanner.json`)
| Key | Default | Meaning |
|---|---|---|
| `motor.device`, `step_deg`, `firmware` | `/dev/scanner-motor`, 30, `/usr/share/scanner/pico/main.py` | Motor board: serial device, turn between the stations of `scan` (below 45), firmware installed on the board |
| `capture.exposure_us` | 8000 | Exposure for scan, snapshot and the laser-plane sets. 10 ms so the turntable dots are bright enough; a shorter value gives a sharper laser line and less motion blur, but the dots then need a lamp or more gain. Separate from `calib_exposure_us`, so the two can be tuned apart |
| `capture.calib_exposure_us` | 10000 | Exposure for the calibration board pairs only (`calib_pair`); the board is static and dark at 2 ms. Must be below the frame period minus 100 us |
| `capture.gain` | 6.0 | Analogue gain for scan, snapshot, preview and the laser-plane sets |
| `capture.calib_gain` | 1.0 | Analogue gain for the camera calibration board pairs (the board is a bright screen or print: gain 1 keeps it from clipping) |
| `capture.fps` | 10 | Trigger rate. The IMX296 accepts a pulse about every 16.6 ms at full frame (60 fps); above that it takes every second pulse. Each camera converts its frames on its own thread, so 60 fps is reached with both cameras |
| `capture.frames_per_set` | 3 | Pairs per block in a stop-set |
| `capture.pair_tolerance_us` | 1000 | Max timestamp difference of a pair |
| `capture.frame_timeout_ms` | 2000 | Per-camera frame timeout |
| `capture.led_for_calib` | false | LED on during calib pairs |
| `capture.min_free_gb` | 1.0 | Refuse to capture below this free space |
| `capture.sessions_dir` | `/var/lib/scanner/sessions` | Session root |
| `capture.calib_dir` | `/var/lib/scanner/calib` | Calibration output |
| `capture.libcamera_config` | `/etc/scanner/libcamera-timeout.yaml` | libcamera pipeline config |
| `io.pwm_sysfs` | `/sys/class/pwm` | PWM sysfs root |
| `io.pwm_device_suffix` | `1f00098000.pwm` | Suffix of the PWM chip's device link |
| `io.pwm_channel` | 2 | PWM channel (GPIO18) |
| `io.gpio_chip_label` | `pinctrl-rp1` | GPIO chip, found by label |
| `io.laser_gpio` / `io.led_gpio` | 23 / 24 | Laser gate and LED pins |
| `io.trigger_mode_param` | `/sys/module/imx296/parameters/trigger_mode` | Kernel parameter for external trigger |
| `io.cam0_id_match` / `io.cam1_id_match` | `i2c@88000` / `i2c@80000` | Camera id substrings |
| `board.cols` / `board.rows` | 11 / 8 | ChArUco squares |
| `board.square_x_mm` / `board.square_y_mm` | 22.0 / 22.0 | Square size |
| `board.marker_ratio` | 0.75 | Marker to square ratio |
| `board.dictionary` | `DICT_4X4_1000` | ArUco dictionary |
| `board.legacy_pattern` | false | OpenCV legacy ChArUco layout |
| `limits.max_cam_rms_px` / `limits.max_stereo_rms_px` | 0.3 / 0.5 | RMS limits |
| `limits.axis_angle_deg` / `limits.axis_angle_tol_deg` | 24 / 5 | Expected angle between camera axes and tolerance |
| `limits.min_coverage` | 0.75 | Minimum image coverage of the board poses |
| `limits.min_corners` | 12 | Minimum ChArUco corners per image |
| `limits.min_images_per_cam` / `limits.min_pairs` | 10 / 8 | Minimum usable images |
| `limits.outlier_factor` | 3.0 | Outlier rejection factor |
| `peaks.threshold` | 300 | Peak threshold (10-bit units) |
| `peaks.min_contrast` | 2.0 | Minimum peak contrast |
| `peaks.second_peak_ratio` / `peaks.split_radius` / `peaks.far_peak_ratio` | 0.5 / 40 / 0.8 | Split-line detection |
| `peaks.max_asymmetry` / `peaks.asym_slack` | 2.0 / 0.15 | Lopsided-peak rejection |
| `peaks.max_run` | 40 | Maximum width of a peak run |
| `peaks.method` | `auto` | Sub-pixel method: `centroid`, `gauss3` (log-parabola on 3 pixels), `auto` (gauss3 for lines thinner than `auto_fwhm`, else centroid), `steger` (ridge of the smoothed picture, across the line whatever its slant; best on dim or speckled lines). With `tail_level` above 0 the first three are not used for the position, only `steger` is |
| `peaks.steger_sigma` | 3.0 | Smoothing of `steger` in pixels (0.8..8), across and along the line: more takes out more speckle and rounds edges more |
| `peaks.auto_fwhm` | 4.0 | FWHM for the automatic window |
| `peaks.sat_level` / `peaks.sat_max_fwhm` | 1023 / null | Saturation handling |
| `peaks.tail_level` / `peaks.smooth_px` | 0.15 / 0.7 | Line center: centroid of everything above background + `tail_level` of the peak (0 = use `method` instead), after a Gaussian smoothing of this sigma over neighboring lines (0 = none) |
| `profile.swept_laser`, `max_gap_mm` | false, 0.15 | The laser is moved by hand or a mechanism (also `scan-pose --swept-laser`): the calibrated laser plane is not used, points come from the two cameras alone (epipolar pairing; a pair whose rays pass further than `max_gap_mm` apart is dropped, counted in `rejected_plane`; no one-camera points), and the laser is searched on the turntable as a whole: cut left and right of the disc edge and below its lowest edge in each image (the disc edge, `turntable.disc_radius_mm`, plus `peaks.roi_margin_px`); nothing is cut above, since a part reaches up in the picture; no depth is used. The scan log says SWEPT LASER and the image share searched. Without a turntable calibration the whole image is searched |
| `profile.line_neighbors` / `line_radius_mm` | 2 / 0.8 | Scan: a point is kept only if this many other points of the same laser line are within this distance, which drops floating points before they are stored or sent (0 = off) |
| `profile.sheet_reject_mm` | 0.3 | Scan with the servo: the laser's light is a flat sheet turning around one fixed axis, so every picture has one laser plane, found from its points. A pair of peaks further from it than this is dropped (a reflection; counted as `off_sheet`), nearer ones weigh less with the distance: 1 / (1 + (distance / 0.06 mm)^2). The axis is learned from the first station scanned after a calibration, made better with the following stations, and kept in `calib/laser_axis.json`; when the pictures stop fitting it (a bump) it is not used and learned again. 0 = off |
| `profile.line_trim` | 2 | Scan: this many points are dropped at each end of every piece of a laser line (a piece ends where image rows are missing or the next point is further than `line_radius_mm`): edge noise sits there. Counted as `trimmed` in the stats (0 = off) |
| `profile.snr_ref` | 400 | Scan: a peak dimmer than this many counts (10-bit, raw) counts with (peak / this)^2 of its weight, so the points of a dark surface (blue cover, black plastic) are kept but weigh less in the cloud and the mesh; 0 = all peaks equal. Set `peaks.threshold` low (120) to detect dark surfaces at all |
| `profile.doubtful_weight` | 0.25 | Scan: a line the peak finder calls Split or Lopsided is not dropped but kept at this share of its weight (a pair of two doubtful peaks counts 0.25 x 0.25); 0 = drop them as before. The weight reaches the browser, where it counts in the cloud and the mesh |
| `peaks.reject_saturated` | false | Drop thin lines that reach `sat_level` (false: keep them, centered by the half-height edges) |
| `peaks.roi_margin_px` / `peaks.roi_z_min_mm` / `peaks.roi_z_max_mm` | 100 / 250 / 520 | Scan: search the laser only this far around where the calibrated laser plane meets that depth range (margin <= 0: whole line). Fixed laser plane only |
| `profile.line_axis` | `rows` | Search direction across the laser line: `rows` = one peak per image row, for a laser line that is vertical in the image (cameras mounted landscape) |
| `profile.match_radius_px` | 3.0 | Cross-camera match radius |
| `profile.plane_reject_sigma`, `plane_reject_mm` | 3.0, 0.5 | A pair of peaks further from the laser plane than 3 x max(sigma x the plane's fit rms, this many mm) is dropped (reflections, a second bounce in a hole); one between 1 x and 3 x is kept with its weight scaled by (limit / distance)^2. Pairs are found by the epipolar geometry, not by the plane, so a plane that is a few tenths off does not lose them; every kept pair is moved onto the plane. A peak with no partner becomes a one-camera point (its ray cut with the plane), weighted down where the ray meets the plane at a shallow angle |
| `profile.ransac_inlier_mm` / `profile.ransac_iters` | 0.1 / 500 | Plane fit RANSAC |
| `turntable.enabled` | true | Use the turntable pose in `scan` when `calib.json` has a turntable calibration |
| `turntable.dots`, `index_every` | 72, 18 | Dots on the bevel; every 18th is the larger index dot (at 0, 90, 180, 270 deg) |
| `turntable.ring_radius_mm`, `ring_z_mm` | 87.5, -2.5 | CAD ring of the dot centers (z below the top plane); only the start of the calibration, which then fits every dot |
| `turntable.dot_radius_mm`, `index_radius_mm`, `bevel_deg` | 2.0, 2.75, 45 | Dot sizes and the bevel's normal elevation: predicts the blob size and where its centroid lands |
| `turntable.min_contrast` | 4 | Counts a dot must rise above its surroundings, measured on a smoothed copy (on the rig without a lamp: about 5 at 2 ms, 30 at 10 ms) |
| `turntable.min_dots` | 8 | Dots over both cameras needed for a pose |
| `turntable.motion_margin_px` | 16 | Search window beyond the dot's own size: how far the pose prediction may be off |
| `turntable.sigma_px` | 0.15 | Assumed noise of a dot center (weights and uncertainty) |
| `turntable.min_step_deg` | 0.08 | Unused since 0.2.59 (the scan applies one fixed pose, so there is no per-frame motion to test). Still accepted so older config files load |
| `turntable.wobble_smooth_s` | 0.4 | Unused since 0.2.59 (the scan does not track the dots). Still accepted so older config files load |
| `turntable.crop_radius_mm`, `crop_z_min_mm`, `crop_z_max_mm` | 100, -1, 250 | A scan keeps only points inside this cylinder over the disc (turntable frame: z = 0 at the disc top, radius from the axis). Drops the desk, the stand and far single-camera outliers (rays nearly parallel to the laser plane) |
| `turntable.disc_radius_mm` | 90 | Radius of the disc (diameter 180). Only for the swept-laser search: the image ROI is the pixel box of the disc edge at table level (left, right, lowest edge) plus `peaks.roi_margin_px`, open at the top. `peaks.roi_margin_px` 0 switches the laser ROI off (whole image) |
| `turntable.roi_extra_mm` | 20 | With a turntable calibration, the laser peaks are searched only where the laser plane meets the crop cylinder widened by this many mm (radius and both heights), plus `peaks.roi_margin_px` pixels: only that part of each image is searched and triangulated. A tilting disc needs a wider crop, and so a wider ROI. A negative value uses the depth range `peaks.roi_z_*` instead. A scan log line gives the share of the image kept |
| `turntable.exposure_us`, `gain` | 10000, 6.0 | Exposure and gain of `turntable-calib` only (the dots need light); independent of the camera calibration and of the scan |
| `turntable.calib_min_turn_deg`, `calib_max_seconds` | 340, 180 | `turntable-calib` ends after this turn or this time |
| `turntable.pose_frames`, `pose_still_deg`, `pose_still_mm`, `pose_timeout_s` | 30, 0.1, 0.2, 60 | `pose`: frames averaged once the disc is still (first and second half agree within this turn and shift), and the time it waits for that |
| `turntable.pose_min_arc_deg` | 90 | A pose needs dots over at least this much of the ring; dots bunched on one side fix the tilt badly. `pose` prints the number of different dots and their arc |

## File formats
### Session
`/var/lib/scanner/sessions/<YYYY-MM-DD_HHMM>_<name>/` (a `_2`, `_3` suffix on a name clash). The path of the current one is in `/var/lib/scanner/current_session`.

    session.json                 name, created, software_version, config snapshot, camera_ids (after first capture)
    NNNN_<type>[_stepKKK]_<index>/
        cam0.png, cam1.png       16-bit grayscale PNG, values 0-1023, sensor orientation
        pair.json
    profiles/stepKKK.ply, stepKKK.json    after `scanner profile`

`<type>` is `calib`, `laser_on`, `laser_off`, `marker` (LED) or `snapshot`. NNNN counts up through the session. Examples: `0001_calib_0`, `0002_laser_on_step003_1`.

### pair.json
`type, step (-1 for calib), index, t_cam0_ns, t_cam1_ns, dt_us, seq_cam0, seq_cam1, exposure_us, gain, fps`.

### calib.json
`/var/lib/scanner/calib/calib.json`. A new calibration moves the previous file to `calib_<timestamp>.json`; each `calibrate` or `fit-plane` run writes its report (`calib_report.txt` or `plane_report.txt`, plus overlays) to `calib/<timestamp>/`.
- `version, created, software_version`
- `board`: `rows, cols, square_x_mm, square_y_mm, marker_ratio, dict, legacy_pattern`
- `cam0`, `cam1`: `K` (3x3), `dist`, `size`, `rms`
- `stereo`: `R`, `T` (mm), `rms`, `baseline_mm`, `axis_angle_deg`; `turntable-calib` corrects `R` and `T` by the turn it finds
- `laser_plane`: `null` until `fit-plane`, then `n` (unit normal), `d`, `rms_mm`, `n_points`, `date`; the plane is `n . X = d` in the rig frame

### Profile
`stepKKK.ply`: binary little-endian, vertex properties `float x, y, z` (mm), `float weight`, `uchar source` (0 = cam0 only, 1 = cam1 only, 2 = both cameras), `uint frame` (pair index within a scan, 0 for `profile`), `float u, v` (cam0 pixel of the point; for a one-camera point from cam1, that camera's pixel), `uchar red, green, blue` (gray from the scan-start snapshot; 0 in `profile` files). `scanner scan` writes the same format to RAM (`scan.ply`) and keeps it valid after every append, so a stopped or killed scan still opens. The header carries `comment source 0=cam0 1=cam1 2=both`; files without it predate these codes (re-run `scanner profile`). A stop with no laser gives a valid empty PLY.

`stepKKK.json`: `step, points, two_cam, one_cam0, one_cam1, rejected_plane, unmatched, plane_drift_mm, gap_mean_mm` (null if not finite), `reasons_cam0` and `reasons_cam1` (counts of `Ok, NoLaser, Split, Lopsided, TooWide, Saturated`), `elapsed_ms`.

## Turntable pose (`src/turntable/`)
- **Dots.** `refine_blob` finds one dot in a window: background = median of the window border, blob = pixels connected to the brightest spot above half its height, centroid weighted by height (1/50 px on a clean dot). `detect_all` finds every dot in the image on a quarter-size copy (about 1 ms) and is used only to find the turntable (start, or after the dots were lost).
- **Pose.** `solve_pose` fits the 6 pose parameters of the turntable in the rig frame to the dot centers of both cameras (Levenberg-Marquardt, Huber weights, a rejection pass). The prediction of a blob is the centroid of the dot's projected rim, not its projected center: a dot seen at a slant has a centroid off its center by a fraction of a pixel. About 0.5 ms for 60 dots; in synthetic tests 0.003 deg and 0.004 mm.
- **Camera drift.** `fit_station` (`camera_drift.hpp`) fits the pose of a station together with the turn of camera 1 against its calibration, from the same dots (about 0.05 to 0.08 deg five minutes after power-on). The pose and the laser points of the station both use it; `DIR/cameras.csv` records it. Only with a turntable calibration of 0.2.106 or later (`turntable.cam1_fitted`): with an older dot table the scan warns and works as before
- **Tracking.** Windows are placed at the predicted dot positions (the last pose moved on at the last speed) so a frame costs about 1 ms for both cameras on top of the laser peaks. The windows of cam1 run on the cam1 worker thread. A blob must have the predicted size (this also tells the large index dots from the others).
- **Finding the turntable.** Blobs of the two cameras are paired by their ray distance, a circle of the known radius is fitted to the 3D points (RANSAC), then every dot position is tried as dot 0 and the one whose predicted dots (and sizes) fit the blobs best wins. The turn is known up to the 90 deg of the index dots; `turn_deg` is counted from the lock.
- **Calibration.** `TurntableCalibrator` tracks one hand-turned revolution with the CAD table, then alternates (a) every dot fitted from all its sightings with the poses fixed, (b) the table put into its own frame (z = ring normal, origin on the ring center, x through dot 0), (c) the poses fitted again. The mean axis and the wobble around it come from the poses. In synthetic tests the dots end up 0.02 mm from the truth (the CAD table was 0.3 mm off) at 0.06 px rms.
- **Lost lock.** The four index dots are alike, so a search alone knows the table only up to a quarter turn. `acquire()` takes the quarter turn from the disc's offset where that is set (station 1 of a scan), and otherwise the one nearest to the expected angle (the motor's step from the station before; after a lost lock the last angle moved on at the last speed; the disc must be within 45 deg of it), whatever the quarter turns score, and the turn counter goes on in the same table frame; the first frames after it are predicted with the speed from before. A scan that turns the disc faster than about 2.5 deg a frame (75 deg/s at 30 fps) loses the lock and prints a warning.
- **Web UI report.** `calib-pair` writes `corners.json` (the board corners found in both images) into every pose folder; `GET /api/calib/coverage` gathers them per camera (4 x 4 cells, the points, corners per pose); `calibrate` writes `calib_report.json` next to `calib_report.txt` (also for a failed run), served by `GET /api/calib/report`. The Calibration page shows both, and the turntable panel the dot sightings, the dot error and the wobble.
- **Frame of the points.** `pose` is rig <- turntable; the scan writes `pose^-1 * X`. `AxisPose` splits the pose against the calibrated axis into the turn about it, the tilt of the disc against it and the sideways shift (`poses.csv`).
