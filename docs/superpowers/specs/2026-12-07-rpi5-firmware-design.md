# Raspberry Pi 5 firmware: SD image, stereo capture, laser profiles, calibration

Status: **approved** 2026-12-07; updated with research results (`../../research/`). Agreed in conversation on 2026-12-06/07.

Context: [`../../../../docs/design.md`](../../../../docs/design.md) (selected design), [`../../../../docs/imx296_pi5_setup.md`](../../../../docs/imx296_pi5_setup.md) (camera bring-up), [`../../../../app/docs/turntable_angle_and_fusion.md`](../../../../app/docs/turntable_angle_and_fusion.md) (algorithm spec, sections A and D), [`../../../../stages/stage1_rotation/README.md`](../../../../stages/stage1_rotation/README.md) (stage 1 experiments).

## 1. Goal
1. Build a **flashable SD card image** for the Raspberry Pi 5 with both InnoMaker IMX296 mono cameras (CAM-MIPI296RAW) working on CSI0 and CSI1.
2. A **C++ device program** (`scanner`) that:
   - captures triggered, synchronized stereo pairs (10-bit raw, full frame 1456 × 1088);
   - finds the laser line and computes 3D points per stop (spec D1);
   - calibrates the cameras (spec A1) and the laser plane (spec A4) **on the device**.
3. Serves stage 1 experiments 3, 4, 5, 9, 10, 11, 12 and 13.

### Out of scope (this version)
- The SKR Pico, motors, StallGuard homing (later, `firmware/pico/`).
- The central color camera (IMX477 over USB, later). No placeholder interface: with no web UI there is no preview consumer yet, so it is added when the camera is chosen.
- Any web UI or network control. Control is a command-line program over SSH.
- Rim-dot angle detection, turntable frame, fusion, meshing (spec B, D2–D5).
- 60 fps continuous capture and row windowing.
- Buildroot/Yocto (the product image, later; `scanner` stays free of pi-gen specifics so it carries over).

## 2. Decisions
| Area | Decision | Why |
|---|---|---|
| Image | **pi-gen** (official Raspberry Pi OS builder), Trixie arm64 Lite, precompiled Pi kernel, our own stage. Built in Docker on the Mac (arm64, native). | Reproducible, official kernel and libcamera with imx296 support, no kernel build. Buildroot/Yocto later for the product. |
| Language | **C++20**, CMake | Long-term product path, full control of libcamera buffers, live processing at 60 fps later. |
| Process model | **One process** owns both cameras and runs the whole flow. Capture is a library used by the CLI. No server, no IPC. | We control the flow; nothing else needs the cameras. |
| Control | CLI over SSH (`scanner <subcommand>`); files copied with `rsync`. | No UI in this version. |
| Frames | 10-bit raw, full sensor 1456 × 1088, requested as libcamera **`R16`** (uncompressed; the Pi 5 default `R10_CSI2P` becomes compressed PISP_COMP1). Value = `px >> 6`. Cameras mounted portrait; software rotates only for viewing. | Full sensor; raw 10-bit for the peak finder (review §6). Research: `../../research/libcamera_dual_raw_capture.md`. |
| Trigger | Always in external trigger mode. Pulses from **Pi 5 GPIO18 hardware PWM** behind a `PulseSource` interface (SKR Pico later). | Exact exposure (= low time + 14.26 µs). No switching between trigger and free-run. |
| Laser, LED | GPIO outputs via libgpiod, default **GPIO23** (laser gate) and **GPIO24** (450 nm LED), configurable. | Until the SKR Pico takes over the laser gate. |
| Calibration | **On the device**, C++, OpenCV (objdetect ChArUco, calib3d). | Product path: automatic per-unit calibration (review §6). |
| Build | Docker image: Debian Trixie arm64 + Raspberry Pi apt repository → same libcamera/OpenCV versions as the SD image. Output: a `.deb`. | No cross-compiling (Mac is arm64); the image installs the `.deb`. |
| Libraries | libcamera, OpenCV 4.x (Debian), libgpiod, nlohmann/json, GoogleTest | All packaged in Debian/RPi OS. |
| Storage | 16-bit grayscale PNG (values 0–1023 unchanged) + JSON sidecar | Lossless, viewable, OpenCV and Python read it. |

## 3. Layout
```
firmware/
├── README.md                     # what's here, build, flash, run (rewritten)
├── docs/superpowers/specs/       # this spec
├── os/                           # SD card image (pi-gen)
│   ├── README.md
│   ├── build.sh                  # clones pi-gen at a pinned tag, runs build-docker.sh → os/deploy/*.img.xz
│   ├── config                    # pi-gen config: Trixie arm64, Lite stages, hostname, user, locale
│   └── stage-scanner/            # our stage, after stage2 (Lite)
│       ├── prerun.sh
│       ├── 00-packages/          # libcamera0.x, rpicam-apps-lite, i2c-tools, gpiod, libopencv-*, ...
│       ├── 01-boot-config/       # config.txt additions
│       ├── 02-camera/            # libcamera timeout yaml, modprobe trigger_mode=1
│       └── 03-scanner/           # installs scanner .deb, config, systemd oneshot (camera init)
├── scanner/                      # the C++ device program
│   ├── CMakeLists.txt
│   ├── docker/                   # Dockerfile + build.sh (build, test, package .deb)
│   ├── config/scanner.json       # default config (pins, board sizes, limits)
│   ├── src/
│   │   ├── camera/               # libcamera wrapper: one IMX296, raw stream, Camera interface
│   │   ├── stereo/               # two cameras, pairing by sensor timestamp
│   │   ├── trigger/              # sensor trigger-mode switch
│   │   ├── io/                   # PulseSource (GPIO18 PWM), laser gate, LED
│   │   ├── capture/              # snapshot, calib-pair, stop-set
│   │   ├── storage/              # sessions, PNG + JSON
│   │   ├── laser/                # peak finder (port of laserline.py)
│   │   ├── geometry/             # undistort, rays, triangulation, ray∩plane, plane fit
│   │   ├── calib/                # ChArUco, camera + stereo calibration, calib.json
│   │   ├── profile/              # per stop: points + weights + stats → PLY
│   │   └── cli/                  # main + subcommands
│   ├── tools/hw_check.sh         # on-device checklist
│   └── tests/                    # GoogleTest; fake camera; golden data
└── pico/README.md                # later: SKR Pico firmware (current firmware/README content moves here)
```
Rule: `os/` only installs the `.deb` and system config. `scanner/` knows nothing about pi-gen.

## 4. SD image (`firmware/os/`)
- pi-gen pinned to tag `2026-12-06-raspios-trixie-arm64` (branch `arm64`). Stages: `stage0 stage1 stage2 stage-scanner`; image exported after `stage-scanner` only (`SKIP_IMAGES` in stage2). `build.sh` copies `stage-scanner/` **into** the pi-gen checkout (its Dockerfile copies only the checkout).
- **Image name:** `scanner3d-<date>.img.xz` in `firmware/os/deploy/`.
- **Access:** hostname `scanner3d`, user `scanner` (in groups `video`, `i2c`, `gpio`), SSH enabled, **key only**: `build.sh` takes the public key from `SSH_PUBKEY_FILE` (default `~/.ssh/id_ed25519.pub`, else `id_rsa.pub`; fails if none). `PUBKEY_ONLY_SSH=1`. `FIRST_USER_PASS` is a random password generated per build (needed for `DISABLE_FIRST_BOOT_USER_RENAME=1`), written to `os/deploy/credentials.txt` (git-ignored) for the local console; SSH never accepts it. `PASSWORDLESS_SUDO=1`, `ENABLE_CLOUD_INIT=0`. Wi-Fi not baked in (set with Raspberry Pi Imager or on the boot partition); Ethernet with DHCP.
- **`config.txt` additions:**
  ```
  camera_auto_detect=0
  dtoverlay=imx296,always-on,cam0
  dtoverlay=imx296,always-on,cam1
  dtparam=i2c_arm=on
  dtoverlay=pwm,pin=18,func=2
  gpio=23,24=op,dl
  ```
  `gpio=23,24=op,dl`: the firmware drives the laser gate (GPIO23) and LED (GPIO24) low from boot, before Linux runs. GPIO18 = RP1 PWM0 channel 2 (research: `../../research/pigen_pwm_trigger.md`). `always-on` per the InnoMaker manual §4.3.
- **Trigger mode at boot:** `/etc/modprobe.d/imx296.conf` with `options imx296 trigger_mode=1`. The driver applies it at every stream start, for both cameras.
- **libcamera timeout:** `/etc/scanner/libcamera-timeout.yaml` (copy of the pisp `example.yaml` with `camera_timeout_value_ms: 60000`); the `scanner` binary sets `LIBCAMERA_RPI_CONFIG_FILE` to it before creating the camera manager.
- **InnoMaker tool:** not installed (its trigger registers are overwritten by the driver; see §5.2). `i2c-tools` is installed for manual checks.
- **Data dirs:** `/var/lib/scanner/{sessions,calib}` owned by `scanner` (created by the stage; the .deb's `/usr/lib/tmpfiles.d/scanner.conf` also creates them at boot).
- **Non-root PWM:** Raspberry Pi OS's `/usr/lib/udev/rules.d/99-com.rules` already gives group `gpio` access to `/sys/class/pwm` (rule on `SUBSYSTEM=="pwm", ACTION!="remove"`); the .deb ships `/etc/udev/rules.d/99-scanner-pwm.rules` with the same rule as a fallback.
- **Verification (Pi):** `rpicam-hello --list-cameras` lists two imx296; `scanner status` reports both open and in trigger mode.
- **Verification (Mac):** the build finishes and produces the `.img.xz`; the image's rootfs contains the `.deb`'s files and the `config.txt` lines (checked by mounting the image in the build container).

## 5. `scanner` program
### 5.1 Commands
```
scanner status                                   # cameras, trigger mode, PWM (+ export writable), GPIO, disk, calib present
scanner off                                      # laser + LED low, PWM disabled if exported; no cameras (after a crash)
scanner snapshot [--exp-us N] [--gain G] [--laser] [--led]
                                                 # one pair → /tmp/scanner/snapshot_cam{0,1}.png (8-bit, rotated) + histogram/clipping stats on stdout
scanner session new <name>                       # creates and selects a session
scanner calib-pair                               # one pair, laser off (LED or room light), saved in the current session
scanner stop-set --step K [--n N]                # N laser-on, N laser-off, N LED pairs, saved
scanner calibrate <session>                      # spec A1 → calib.json + report
scanner fit-plane <session>                      # spec A4 → laser plane into calib.json + report
scanner profile <session> [--step K]             # spec D1 per stop → PLY + stats
```
Global options: `--config <file>` (default `/etc/scanner/scanner.json`), `--verbose`. Exit code 0 on success, non-zero with a one-line error naming the cause.

### 5.2 Camera and trigger
1. Set `LIBCAMERA_RPI_CONFIG_FILE`, start the libcamera `CameraManager`, find two cameras whose model is `imx296`, map them to `cam0`/`cam1` by their id (CSI port). Fewer than two → error naming the missing port.
2. **Trigger mode on**, before streaming: the kernel module parameter `/sys/module/imx296/parameters/trigger_mode` = 1 (set at boot by modprobe options; `scanner` checks it and writes it if it is 0 and it has permission, else fails with a clear message). The driver writes `0x300B`/`0x30AE` at every stream start from this value, so InnoMaker's I2C writes (`0x300B=1, 0x30AE=1`) would be overwritten; they are not used.
3. Configure one **raw stream** per camera: `sensorConfig{bitDepth=10, outputSize=1456×1088}`, `pixelFormat = formats::R16`, `bufferCount = 8`; validate must end with R16 (else error). Controls passed to `start()`: `ExposureTimeMode=Manual`, `AnalogueGainMode=Manual`, fixed `AnalogueGain`. Convert to `uint16` 0–1023 with `px >> 6`, honoring `stride`. Check `FrameSuccess` and sequence gaps.
4. Start streaming. With no pulses no frames arrive; that is normal. A capture that receives no frame within `frame_timeout_ms` (default 2000) fails with "no frames from camN: check trigger wiring".

### 5.3 PulseSource (GPIO18 PWM)
- Interface: `start(fps, exposure_us)`, `stop()`. Implementation via `/sys/class/pwm`: the chip is found at runtime as the `pwmchipN` whose `device` link ends in `1f00098000.pwm` (number varies), channel 2. Polarity `inversed`, duty = low time = `exposure_us − 14.26`, period = `1e6 / fps`. Exposure must be < period − 100 µs.
- Hardware PWM cannot count pulses: the capture code starts the PWM, counts **paired** frames, stops the PWM after N pairs, and discards extra frames that arrive after stop.
- Idle: no pulses (no preview needed).

### 5.4 Pairing
- Each frame carries libcamera `SensorTimestamp` (ns). Frames from cam0 and cam1 whose timestamps differ by ≤ `pair_tolerance_us` (default 1000) form a pair; the older unmatched frame is dropped and counted.
- Per capture, report: pairs, dropped frames per camera, max |Δt|. Target with shared trigger wiring: |Δt| < 100 µs (checked by `hw_check.sh`).

### 5.5 Capture actions
| Action | Sequence | Saved |
|---|---|---|
| `snapshot` | laser/LED as requested, 1 pair | `/tmp/scanner/`, 8-bit PNG (value >> 2), rotated to portrait; stdout: mean, p99, clipped pixel count (= 1023) per camera |
| `calib-pair` | laser off, LED optional (config), 1 pair | session, `NNNN_calib/` |
| `stop-set` | laser on → N pairs; laser off → N pairs; LED on → N pairs; all off | session, `NNNN_stepKKK_{laser_on,laser_off,marker}_i/` |
Laser and LED are switched only while the PWM is stopped. Every exit path (error, signal, normal end) switches laser and LED off and stops the PWM (RAII guard + SIGINT/SIGTERM handler).

### 5.6 Storage
```
/var/lib/scanner/sessions/2026-12-07_1530_calib01/
├── session.json        # created, name, software version, config snapshot, camera ids
├── 0001_calib/
│   ├── cam0.png        # 16-bit grayscale, raw values 0–1023, sensor orientation (not rotated)
│   ├── cam1.png
│   └── pair.json       # {type, step, index, t_cam0_ns, t_cam1_ns, dt_us, exposure_us, gain, fps}
└── 0002_step003_laser_on_0/ …
```
Free space < 1 GB → captures refused with an error. The current session is stored in `/var/lib/scanner/current_session`.

### 5.7 Laser peak finder (`laser/`)
Port of `oak4dpr/src/oak_scanner/laserline.py` `find_peaks`, adapted:
- Input: laser-on frame and laser-off frame (`uint16`, 10-bit). Background = laser-off (per-pixel subtraction, clamped at 0). Clipping checked on the raw laser-on frame (`sat_level` = 1023).
- **Search direction:** across the laser line. The line is vertical in the scene and the sensor is mounted portrait, so the line runs along the sensor's long (1456) axis; each of the 1456 sensor lines across it gets at most one peak. The axis is a config value (`line_axis`), checked on the first real frames.
- Same parameters, defaults and reason codes as the Python version (`OK, NO_LASER, SPLIT, LOPSIDED, TOO_WIDE, SATURATED`), thresholds rescaled from 8-bit to 10-bit (× 4).
- Sub-pixel methods: `centroid`, `gauss3`, `auto` (as in Python).
- Output per line: sub-pixel position, peak value, FWHM, reason, clipped flag.

### 5.8 Geometry and profiles (`geometry/`, `profile/`)
Spec D1, steps 2–4:
1. Undistort each camera's peak positions (`cv::undistortPoints`) → normalized rays in that camera's frame. The **rig frame** = cam0's camera frame.
2. **Partner search:** for each cam0 peak, intersect its ray with the laser plane, project the 3D point into cam1, and look for a cam1 peak within `match_radius_px` (default 3) of that place.
3. **Both cameras:** triangulate the two rays (midpoint of the closest points, or `cv::triangulatePoints` on undistorted points). Distance to the plane > `plane_reject_sigma` (default 3) × the plane fit RMS → dropped as reflection/wrong match.
4. **One camera:** its ray ∩ laser plane, weight × 1/1.4² (relative to a two-camera point).
5. Weight per point from peak height and FWHM (as `pair_weight` in Python). View-angle and edge weights: later.
6. **Output per stop:** `profiles/stepKKK.ply` (binary PLY: x y z in mm, weight, source 1/2) and `profiles/stepKKK.json` (counts per reason code per camera, one-/two-camera point counts, mean distance of two-camera points to the plane = plane drift, timing in ms).
7. The N laser-on/off pairs of a stop are processed one by one (no averaging of images); all points go into the stop's PLY.

### 5.9 Calibration (`calib/`)
**`calibrate <session>`** (spec A1):
- Board from config: 11 × 8 squares, `DICT_4X4_1000`, **square size along rows and along columns measured separately** (review 3.5), marker/square ratio 0.75. Defaults: the 22 mm board.
- Detection: `cv::aruco::CharucoDetector` per image; an image needs ≥ 12 corners.
- Board stretch: object points scaled by the row size in x and the column size in y.
- Per camera: `cv::calibrateCamera`, 5-coefficient distortion. Then `cv::stereoCalibrate` with `CALIB_FIX_INTRINSIC` on pairs where both cameras have ≥ 12 common corners.
- Outliers: images/pairs with reprojection error > 3 × median are dropped and the fit is repeated once.
- **Report** `calib/<date>/calib_report.txt` and corner overlay images `calib/<date>/overlay_*.png`: RMS per camera and stereo, per-image error, used/dropped images, baseline (mm), angle between optical axes (°), image coverage (fraction of a 4 × 4 grid with corners).
- **Warnings** (initial values, from `docs/calibration_plan.md` §3 when measured): camera RMS > 0.3 px, stereo RMS > 0.5 px, axis angle outside 60 ± 5°, coverage < 75%.
- **Result:** `/var/lib/scanner/calib/calib.json`; the previous file is kept as `calib_<date>.json`.

**`fit-plane <session>`** (spec A4):
- Input: the session's stop-sets (laser on/off) of a matte object or the flat board at several distances.
- No plane yet, so partner search runs along the epipolar line (from the stereo calibration) within `match_radius_px`; one candidate only, else skipped.
- Triangulate, RANSAC plane (inlier distance 0.1 mm, default), then least squares on the inliers.
- Report: RMS, inlier share, point count, and the residual against the position along the line (10 bins) → "smile" warning if the bin means span > 2 × RMS. A bent-surface model is later work.
- Writes `laser_plane {n, d, rms_mm, n_points, date}` into `calib.json`.

**`calib.json`:** `{version, created, software_version, board {rows, cols, square_x_mm, square_y_mm, dict}, cam0 {K, dist, size, rms}, cam1 {...}, stereo {R, T, rms, baseline_mm, axis_angle_deg}, laser_plane {...} | null}`.

### 5.10 Configuration (`/etc/scanner/scanner.json`)
Pins (trigger PWM chip/channel, laser, LED), exposure/gain/fps defaults, frames per set, `pair_tolerance_us`, `frame_timeout_ms`, `line_axis`, peak finder parameters, board definition, match radius, reject limits, free-space limit. Unknown keys → error (catches typos).

## 6. Error handling
| Situation | Behavior |
|---|---|
| A camera missing | `status` shows it; capture commands exit non-zero naming the port. |
| No frames within timeout | Exit non-zero: "no frames from camN: check trigger wiring / trigger mode". |
| Unpaired frames | Dropped and counted; capture fails if fewer than N pairs after `2 × N + 5` pulses. |
| Disk < 1 GB | Captures refused. |
| Any exit | Laser, LED off; PWM stopped (RAII + signal handler). |
| `profile` without laser plane | Two-camera points only (epipolar search, as in `fit-plane`), with a warning. |
| `calibrate` with too few usable images (< 10 per camera, < 8 pairs) | Exit non-zero, report still written. |

## 7. Testing
**On the Mac (Docker, `scanner/docker/build.sh test`):**
- Unit tests (GoogleTest): 10-bit unpack; pairing (tolerance, drops, ordering); session/file writer and JSON round trip; PWM sysfs writer against a temp directory; config validation.
- **Fake camera** (`Camera` interface) that plays frames from a folder → capture actions and storage tested without hardware.
- **Peak finder golden tests:** a small Python script runs `laserline.py find_peaks` on synthetic lines (known center, widths 1.5–8 px, noise, clipping, split, lopsided) and on a few saved OAK frames from `oak4dpr/scans/`; its output is stored as test data; the C++ port must match position within 0.01 px and reason codes exactly. Thresholds are given to both in the same units.
- **Geometry tests:** synthetic rig (two cameras 60° apart, known plane); project known 3D points → peaks → `profile` must return them within 1e-6 mm (no noise) and within the expected noise with noise added.
- **Calibration tests:** render ChArUco board images with known K/dist/poses in OpenCV (synthetic) → `calibrate` recovers them (fx within 0.5%, baseline within 0.5 mm); `fit-plane` on synthetic points recovers the plane.

**On the Pi (`tools/hw_check.sh`):**
1. Two imx296 cameras listed by `rpicam-hello --list-cameras`.
2. `scanner status`: both open, trigger mode on.
3. `scanner snapshot` 10×: max |Δt| < 100 µs, no drops.
4. Exposure check: snapshot at 1 ms and 2 ms of a static scene → mean brightness ratio 1.8–2.2.
5. Laser gate check: laser on vs off snapshot differ in the line region.

## 8. Open items (resolve during implementation)
Resolved by research (2026-12-07, `../../research/`): trigger method (kernel parameter), PWM overlay and channel, raw format (R16). Still open, on the Pi:
1. The PWM chip number and the camera id strings for CSI0/CSI1 (`i2c@88000` / `i2c@80000`), checked by `hw_check.sh`.
2. Whether the installed libcamera has the May 2026 fix for the crash with nonzero `camera_timeout_value_ms`.
3. `line_axis` on the real rig (§5.7).
4. Laser module input: TTL or a MOSFET on GPIO23 (when it arrives).

Status after implementation (2026-12-07): nothing in this list is resolved yet; the code and the image are done and tested off-hardware. `hw_check.sh` covers items 1 and 2. First Pi checks also include: R16 at 1456x1088 accepted, GPIO 23/24 toggle, and `hw_check` step 5 needs a bright, static scene (the black level of about 60 of 1023 is not subtracted).

## 9. Implementation order (for the plan)
Independent tracks, parallel where possible:
1. **OS image** (`os/`): pi-gen build in Docker, stage, config, image check. Installs a placeholder `.deb` until track 2 delivers.
2. **Build system** (`scanner/docker`, CMake, `.deb` packaging, test runner, config loading, CLI skeleton).
3. **Laser peak finder** + golden tests (needs only 2's skeleton).
4. **Geometry + profiles** (synthetic rig tests).
5. **Calibration** (synthetic board tests).
6. **Camera, trigger, PulseSource, pairing, capture, storage** with the fake camera; real libcamera code compiled but verified only on hardware.
7. **Hardware bring-up** on the Pi: `hw_check.sh`, resolve §8, first stop-set, first calibration.
