# Raspberry Pi 5 firmware Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

**Goal:** A flashable Pi 5 SD image with both IMX296 cameras in trigger mode, plus a C++ `scanner` CLI that captures synchronized 10-bit stereo pairs, calibrates the rig on the device, and turns laser frames into 3D points.

**Architecture:** `firmware/os/` builds Raspberry Pi OS Lite (Trixie arm64) with pi-gen in Docker and installs the `scanner` `.deb`. `firmware/scanner/` is one C++20 CMake project: pure-logic modules (laser, geometry, profile, calib, stereo pairing, storage) are fully unit-tested on the Mac in an arm64 Debian Trixie container; hardware modules (libcamera, PWM, GPIO) sit behind small interfaces with fakes, and are verified on the Pi with `tools/hw_check.sh`.

**Tech Stack:** C++20, CMake ≥ 3.25, Ninja, libcamera (Raspberry Pi fork, RPi apt archive), OpenCV 4.10 (Debian), libgpiod 2.2 (v2 API), nlohmann/json, CLI11, GoogleTest, pi-gen (`2026-12-06-raspios-trixie-arm64`), Docker (OrbStack, native aarch64).

**Spec:** `firmware/docs/superpowers/specs/2026-12-07-rpi5-firmware-design.md`. Research notes (read the ones your task names): `firmware/docs/research/{libcamera_dual_raw_capture,pigen_pwm_trigger,calibration_and_triangulation}.md`.

## Global Constraints
- **No git.** The user manages version control. Never run `git init`, `git add` or `git commit`. "Checkpoint" steps below mean: run the full test suite and report.
- All new files live under `firmware/`. Do not modify anything outside `firmware/` except reading.
- C++20, namespace `scanner`, headers `.hpp`, sources `.cpp`, one class/responsibility per file, files under ~400 lines.
- Units: **mm** for all 3D quantities, pixels for image quantities, µs for exposure, ns for timestamps.
- Rig frame = cam0's camera frame. Stereo extrinsics: `X_cam1 = R * X_cam0 + T` (OpenCV `stereoCalibrate` convention).
- Frames: `uint16` values 0–1023 (10-bit), full sensor 1456 × 1088, sensor orientation (never rotated in storage).
- Peak finder thresholds are in 10-bit units (Python 8-bit defaults × 4).
- Build and test only inside the container: `firmware/scanner/docker/build.sh {image|build|test|package}`. `BUILD_DIR` env var selects the build directory (default `build`); parallel agents must use their own (`BUILD_DIR=build-<task>`).
- Every exit path of a capture switches laser and LED off and stops the PWM.
- Config: unknown keys are an error.
- Default pins: trigger = RP1 PWM0 channel 2 (GPIO18), laser gate GPIO23, LED GPIO24 on the GPIO chip labeled `pinctrl-rp1` (found at runtime, never a fixed `gpiochipN`).
- **One test executable, stubs first:** Task 2 creates every module `.cpp` listed below with stub bodies that `throw std::logic_error("not implemented: <fn>")`, so the project always links. Wave-2 tasks replace their own stub files; while developing, run only your tests: `ctest --test-dir $BUILD_DIR -R '<YourSuite>'`. Never edit another task's files.

## Review Focus
1. **Ctrl-C or an error in the middle of `stop-set`**: laser and LED end up off, PWM stopped, the next `scanner` run works — tested in Task 6 (`CaptureController` with a camera that throws mid-sequence) and Task 7 (signal handler unit test).
2. **One camera misses pulses / timestamps don't match**: the capture fails with a clear error after `2N+5` pulses, never hangs — tested in Task 6 (`Pairer` + `CaptureController` with a fake camera that drops every 3rd frame, and one that never delivers).
3. **Calibration images with no board, or markers found but 0 ChArUco corners (legacy pattern mismatch)**: images skipped with a reason in the report, a specific warning for the legacy case, no crash; too few images → non-zero exit with the report written — tested in Task 5.
4. **A stop where no laser is visible (all lines `NoLaser`)**: `profile` writes a valid empty PLY and zero stats, no division by zero/NaN in JSON — tested in Task 4.
5. **Missing or mistyped config / missing `calib.json`**: one-line error naming the file and key, non-zero exit — tested in Task 2 (config) and Task 7 (CLI without calib).

---

## Dependency graph and waves
```
Wave 1:  Task 1 (OS image)          Task 2 (scanner skeleton + all interface headers)
Wave 2:  Task 3 (peaks)  Task 4 (geometry+profile)  Task 5 (calibration)  Task 6 (io, pairing, capture, storage)   [all need Task 2 only]
Wave 3:  Task 7 (libcamera camera + CLI + hw_check)   [needs 3–6]
Wave 4:  Task 8 (image integration, READMEs)          [needs 1 and 7]
```
Wave 2 tasks touch disjoint directories. They share `CMakeLists.txt` files created in Task 2 and must not edit another module's directory.

---

### Task 1: SD image build (`firmware/os/`)

**Files:**
- Create: `firmware/os/build.sh`, `firmware/os/config.template`, `firmware/os/README.md`, `firmware/os/.gitignore`
- Create: `firmware/os/stage-scanner/prerun.sh`, `EXPORT_IMAGE`
- Create: `firmware/os/stage-scanner/00-packages/00-packages`
- Create: `firmware/os/stage-scanner/01-boot-config/00-run.sh`
- Create: `firmware/os/stage-scanner/02-camera/00-run.sh`, `files/libcamera-timeout.yaml`, `files/imx296.conf`
- Create: `firmware/os/stage-scanner/03-scanner/00-run.sh`, `files/` (receives the `.deb`)
- Create: `firmware/os/tools/check_image.sh`
- Read: `firmware/docs/research/pigen_pwm_trigger.md`

**Interfaces:**
- Consumes: optionally `firmware/scanner/dist/scanner_*_arm64.deb` (from Task 2/7). If none exists, `SCANNER_DEB=skip` builds without it.
- Produces: `firmware/os/deploy/scanner3d-<YYYY-MM-DD>.img.xz` and `firmware/os/deploy/credentials.txt`.

- [ ] **Step 1: `build.sh`**
  - `set -euo pipefail`; resolve its own dir.
  - Clone `https://github.com/RPi-Distro/pi-gen.git` into `os/.work/pi-gen` at tag `2026-12-06-raspios-trixie-arm64` (re-use if present and at that tag).
  - Remove and re-copy `stage-scanner/` into `os/.work/pi-gen/stage-scanner/` (pi-gen's Dockerfile copies only its checkout). Create `os/.work/pi-gen/stage2/SKIP_IMAGES`.
  - Copy the `.deb`: `SCANNER_DEB` env = path, or newest `../scanner/dist/scanner_*_arm64.deb`, or `skip`. No deb and not `skip` → error with the hint.
  - SSH key: `SSH_PUBKEY_FILE` or `~/.ssh/id_ed25519.pub` or `~/.ssh/id_rsa.pub`; none → error.
  - Generate `FIRST_USER_PASS` (`openssl rand -base64 18`), write `deploy/credentials.txt` (`user scanner / password … — console only, SSH is key-only`), chmod 600.
  - Render `config.template` → `os/.work/pi-gen/config` with: `IMG_NAME=scanner3d`, `RELEASE=trixie`, `TARGET_HOSTNAME=scanner3d`, `FIRST_USER_NAME=scanner`, `FIRST_USER_PASS=…`, `DISABLE_FIRST_BOOT_USER_RENAME=1`, `ENABLE_SSH=1`, `PUBKEY_SSH_FIRST_USER="…"`, `PUBKEY_ONLY_SSH=1`, `PASSWORDLESS_SUDO=1`, `ENABLE_CLOUD_INIT=0`, `LOCALE_DEFAULT=en_US.UTF-8`, `KEYBOARD_KEYMAP=us`, `TIMEZONE_DEFAULT=Etc/UTC`, `DEPLOY_COMPRESSION=xz`, `STAGE_LIST="stage0 stage1 stage2 stage-scanner"`.
  - Run `./build-docker.sh` (with `CONTINUE=1` if the `pigen_work` container exists and `REBUILD` is not set; `REBUILD=1` removes it first). Copy `.work/pi-gen/deploy/*.img.xz` to `os/deploy/scanner3d-<date>.img.xz`.
- [ ] **Step 2: stage contents**
  - `prerun.sh`: `#!/bin/bash -e` + `if [ ! -d "${ROOTFS_DIR}" ]; then copy_previous; fi`. `EXPORT_IMAGE`: `IMG_SUFFIX=""`.
  - `00-packages`: `libcamera0.8 libcamera-ipa libcamera-tools rpicam-apps-lite i2c-tools gpiod libgpiod3 libopencv-core410 libopencv-imgproc410 libopencv-imgcodecs410 libopencv-calib3d410 libopencv-objdetect410 rsync` (check exact Trixie package names with `apt-cache` inside the pi-gen container if one fails; `libcamera0.8` comes from the RPi archive).
  - `01-boot-config/00-run.sh`: append to `${ROOTFS_DIR}/boot/firmware/config.txt` (idempotent — skip if the marker line `# scanner3d` exists):
    ```
    # scanner3d
    camera_auto_detect=0
    dtoverlay=imx296,always-on,cam0
    dtoverlay=imx296,always-on,cam1
    dtparam=i2c_arm=on
    dtoverlay=pwm,pin=18,func=2
    ```
  - `02-camera/00-run.sh`: install `files/libcamera-timeout.yaml` → `/etc/scanner/libcamera-timeout.yaml` (content: `{"version": 1.0, "target": "pisp", "pipeline_handler": {"camera_timeout_value_ms": 60000}}` — compare against `/usr/share/libcamera/pipeline/rpi/pisp/example.yaml` in the rootfs and keep its structure if it differs); `files/imx296.conf` → `/etc/modprobe.d/imx296.conf` (`options imx296 trigger_mode=1`); add user `scanner` to groups `video i2c gpio` via `on_chroot`.
  - `03-scanner/00-run.sh`: if `files/*.deb` exists, copy it into `${ROOTFS_DIR}/tmp/` and `on_chroot` `apt-get install -y /tmp/scanner_*.deb && rm /tmp/scanner_*.deb`; always create `/var/lib/scanner/{sessions,calib}` owned by `scanner`.
- [ ] **Step 3: `tools/check_image.sh <img.xz>`** — runs in a privileged `debian:trixie` container: decompress to a temp file, `losetup -P`, mount partitions read-only, and assert: `config.txt` contains all six lines above; `/etc/modprobe.d/imx296.conf` has `trigger_mode=1`; `/etc/scanner/libcamera-timeout.yaml` exists; `/home/scanner/.ssh/authorized_keys` non-empty; `sshd_config` (or `sshd_config.d/*`) has `PasswordAuthentication no`; `/var/lib/scanner/sessions` exists; if built with a deb, `/usr/bin/scanner` exists. Prints PASS/FAIL per check, exit 1 on any FAIL.
- [ ] **Step 4: Run the build** — `cd firmware/os && SCANNER_DEB=skip ./build.sh` (takes 30–90 min; run in the background and wait). Expected: `deploy/scanner3d-*.img.xz` exists.
- [ ] **Step 5: Verify** — `tools/check_image.sh deploy/scanner3d-*.img.xz`. Expected: all PASS (the `/usr/bin/scanner` check is skipped without a deb).
- [ ] **Step 6: `README.md`** — prerequisites (Docker/OrbStack), build command and env vars, flashing (Raspberry Pi Imager "custom image", set Wi-Fi there if needed; or `xzcat … | sudo dd of=/dev/rdiskN bs=4m`), first boot (`ssh scanner@scanner3d.local`), `credentials.txt`, and rebuild tips (`REBUILD=1`). `.gitignore`: `.work/`, `deploy/`.
- [ ] **Step 7: Checkpoint** — report build time, image size, check output.

---

### Task 2: scanner skeleton, build container, config, CLI shell, all interface headers

**Files:**
- Create: `firmware/scanner/CMakeLists.txt`, `firmware/scanner/src/CMakeLists.txt`, `firmware/scanner/tests/CMakeLists.txt`
- Create: `firmware/scanner/docker/Dockerfile`, `firmware/scanner/docker/build.sh`
- Create: `firmware/scanner/config/scanner.json`
- Create: `firmware/scanner/src/common/{image.hpp,image.cpp,config.hpp,config.cpp,errors.hpp,version.hpp.in}`
- Create (headers only, verbatim from this task): `src/laser/peaks.hpp`, `src/geometry/{camera_model.hpp,rays.hpp,plane.hpp,ply.hpp}`, `src/profile/profile.hpp`, `src/calib/{board.hpp,calibrate.hpp,calib_file.hpp,synthetic.hpp,plane_fit.hpp}`, `src/camera/{frame.hpp,camera.hpp}`, `src/stereo/pairer.hpp`, `src/io/{pulse_source.hpp,output_pin.hpp,trigger_mode.hpp}`, `src/storage/session.hpp`, `src/capture/capture_controller.hpp`
- Create: `src/cli/main.cpp` (subcommand shell)
- Create (stub bodies throwing `std::logic_error("not implemented: <fn>")`, one per header function; inline functions excluded): `src/laser/peaks.cpp`, `src/geometry/{rays.cpp,plane.cpp,ply.cpp}`, `src/profile/profile.cpp`, `src/calib/{board.cpp,calibrate.cpp,calib_file.cpp,synthetic.cpp,plane_fit.cpp}`, `src/stereo/pairer.cpp`, `src/storage/session.cpp`, `src/capture/capture_controller.cpp`, `src/io/{sysfs_pwm.cpp,trigger_mode.cpp,gpiod_pin.cpp}`
- Create: `firmware/scanner/.gitignore` (`build*/`, `dist/`)
- Test: `firmware/scanner/tests/common/{test_config.cpp,test_image.cpp}`

**Interfaces:**
- Produces: everything below. Later tasks implement the `.cpp` files for these headers and must not change signatures without updating this plan's consumers.

- [ ] **Step 1: Dockerfile** (`--platform=linux/arm64`, `FROM debian:trixie`):
  ```dockerfile
  FROM --platform=linux/arm64 debian:trixie
  RUN apt-get update && apt-get install -y --no-install-recommends ca-certificates curl gnupg \
   && curl -fsSL https://archive.raspberrypi.com/debian/raspberrypi.gpg.key | gpg --dearmor -o /usr/share/keyrings/raspberrypi.gpg \
   && echo "deb [signed-by=/usr/share/keyrings/raspberrypi.gpg] http://archive.raspberrypi.com/debian trixie main" > /etc/apt/sources.list.d/raspi.list \
   && apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake ninja-build pkg-config file dpkg-dev \
      libcamera-dev libopencv-dev libgpiod-dev nlohmann-json3-dev libcli11-dev libgtest-dev libgmock-dev \
   && rm -rf /var/lib/apt/lists/*
  WORKDIR /src
  ```
  (If the key URL changed, find the current one on archive.raspberrypi.com and note it in the Dockerfile.)
- [ ] **Step 2: `docker/build.sh`** — `image` builds tag `scanner-build:trixie`; `build`/`test`/`package` run `docker run --rm -v <firmware/scanner>:/src -w /src scanner-build:trixie` with: `cmake -S . -B $BUILD_DIR -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo && cmake --build $BUILD_DIR`; `test` adds `ctest --test-dir $BUILD_DIR --output-on-failure`; `package` adds `cpack` into `dist/`. Builds the image automatically if missing.
- [ ] **Step 3: CMake.** Top level: project `scanner` VERSION 0.1.0, C++20, `-Wall -Wextra -Werror=return-type`, options `SCANNER_WITH_LIBCAMERA` (ON), `SCANNER_WITH_GPIOD` (ON), `enable_testing()`. Find: OpenCV (core imgproc imgcodecs calib3d objdetect), nlohmann_json, CLI11, GTest, PkgConfig `libcamera` and `libgpiod` (when ON). `src/CMakeLists.txt`: a static library `scanner_core` whose sources are collected per module with `file(GLOB CONFIGURE_DEPENDS src/<module>/*.cpp)` for modules `common laser geometry profile calib stereo storage capture io` (so wave-2 tasks only add `.cpp` files, never edit CMake); `camera/*.cpp` minus `libcamera_*.cpp` always, and `libcamera_*.cpp` only with `SCANNER_WITH_LIBCAMERA`; `io/gpiod_*.cpp` only with `SCANNER_WITH_GPIOD`. Executable `scanner` from `src/cli/*.cpp`. `tests/CMakeLists.txt`: one `scanner_tests` executable from `file(GLOB_RECURSE CONFIGURE_DEPENDS tests/*.cpp)`, `gtest_discover_tests`, compile definition `SCANNER_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/data"`. CPack DEB: package `scanner`, arch `arm64`, depends via `CPACK_DEBIAN_PACKAGE_SHLIBDEPS ON`, installs `/usr/bin/scanner`, `/etc/scanner/scanner.json` (conffile), `/usr/lib/scanner/hw_check.sh`.
- [ ] **Step 4: Write all interface headers verbatim** (below). Each header compiles on its own (add a test `tests/common/test_headers.cpp` that includes all of them).
- [ ] **Step 5: Write failing config tests** (`tests/common/test_config.cpp`):
  ```cpp
  #include <gtest/gtest.h>
  #include "common/config.hpp"
  #include <fstream>
  using namespace scanner;
  static std::filesystem::path write_tmp(const std::string& s) {
    auto p = std::filesystem::temp_directory_path() / ("cfg_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) + ".json");
    std::ofstream(p) << s; return p;
  }
  TEST(Config, DefaultsWhenEmptyObject) {
    auto c = load_config(write_tmp("{}"));
    EXPECT_EQ(c.capture.frames_per_set, 3);
    EXPECT_DOUBLE_EQ(c.board.square_x_mm, 22.0);
    EXPECT_EQ(c.io.laser_gpio, 23);
  }
  TEST(Config, UnknownKeyIsErrorNamingKey) {
    try { load_config(write_tmp(R"({"capture":{"frames_per_sett":3}})")); FAIL(); }
    catch (const ConfigError& e) { EXPECT_NE(std::string(e.what()).find("capture.frames_per_sett"), std::string::npos); }
  }
  TEST(Config, MissingFileIsErrorNamingPath) {
    EXPECT_THROW(load_config("/nonexistent/scanner.json"), ConfigError);
  }
  TEST(Config, ShippedDefaultFileLoads) {
    EXPECT_NO_THROW(load_config(std::filesystem::path(SCANNER_TEST_DATA) / "../../config/scanner.json"));
  }
  ```
  and `tests/common/test_image.cpp`: `Image16` construction, `at()`, `from_r16()` converts `px<<6` values with a stride larger than `width*2` back to 0–1023.
- [ ] **Step 6: Run** `BUILD_DIR=build-t2 docker/build.sh test` → FAIL (not implemented).
- [ ] **Step 7: Implement** `image.cpp`, `config.cpp` (nlohmann parse; walk the JSON against the known schema; every unknown key → `ConfigError("unknown key 'a.b' in <file>")`; type errors name the key), `version.hpp.in` (configured `SCANNER_VERSION`), `cli/main.cpp` with CLI11 subcommands `status snapshot session calib-pair stop-set calibrate fit-plane profile` that each print `not implemented` and exit 2 (Task 7 fills them), global `--config` (default `/etc/scanner/scanner.json`) and `--verbose`, `--version`.
- [ ] **Step 8: Run** tests → PASS; `docker/build.sh package` → `dist/scanner_0.1.0_arm64.deb` exists; `dpkg-deb -c` lists `/usr/bin/scanner` and `/etc/scanner/scanner.json`.
- [ ] **Step 9: Checkpoint.**

#### Headers (write verbatim; doc comments may be extended, signatures not)

`src/calib/plane_fit.hpp`: written verbatim from **Task 5 → Interfaces → Produces**.

`src/common/errors.hpp`
```cpp
#pragma once
#include <stdexcept>
namespace scanner {
struct ConfigError : std::runtime_error { using std::runtime_error::runtime_error; };
struct HardwareError : std::runtime_error { using std::runtime_error::runtime_error; };
struct CaptureError : std::runtime_error { using std::runtime_error::runtime_error; };
struct CalibError : std::runtime_error { using std::runtime_error::runtime_error; };
}
```

`src/common/image.hpp`
```cpp
#pragma once
#include <cstdint>
#include <cstddef>
#include <vector>
namespace scanner {
// 10-bit sensor image, values 0..1023, row-major, sensor orientation.
struct Image16 {
  int width = 0, height = 0;
  std::vector<uint16_t> data;            // size width*height
  Image16() = default;
  Image16(int w, int h, uint16_t fill = 0);
  uint16_t& at(int x, int y) { return data[size_t(y) * width + x]; }
  uint16_t at(int x, int y) const { return data[size_t(y) * width + x]; }
  bool empty() const { return data.empty(); }
};
// Convert a libcamera R16 buffer (10-bit value << 6, LSB zero padding) with the given stride in bytes.
Image16 from_r16(const uint8_t* buf, int width, int height, size_t stride_bytes);
}
```

`src/common/config.hpp`
```cpp
#pragma once
#include <filesystem>
#include <string>
#include "laser/peaks.hpp"
namespace scanner {
struct CaptureConfig {
  double exposure_us = 2000; double gain = 1.0; double fps = 10; int frames_per_set = 3;
  int pair_tolerance_us = 1000; int frame_timeout_ms = 2000; bool led_for_calib = false;
  double min_free_gb = 1.0;
  std::string sessions_dir = "/var/lib/scanner/sessions";
  std::string calib_dir = "/var/lib/scanner/calib";
  std::string libcamera_config = "/etc/scanner/libcamera-timeout.yaml";
};
struct IoConfig {
  std::string pwm_sysfs = "/sys/class/pwm"; std::string pwm_device_suffix = "1f00098000.pwm"; int pwm_channel = 2;
  std::string gpio_chip_label = "pinctrl-rp1"; int laser_gpio = 23; int led_gpio = 24;
  std::string trigger_mode_param = "/sys/module/imx296/parameters/trigger_mode";
  std::string cam0_id_match = "i2c@88000"; std::string cam1_id_match = "i2c@80000";
};
struct BoardConfig {
  int cols = 11, rows = 8; double square_x_mm = 22.0, square_y_mm = 22.0; double marker_ratio = 0.75;
  std::string dictionary = "DICT_4X4_1000"; bool legacy_pattern = false;
};
struct CalibLimits {
  double max_cam_rms_px = 0.3, max_stereo_rms_px = 0.5, axis_angle_deg = 60.0, axis_angle_tol_deg = 5.0;
  double min_coverage = 0.75; int min_corners = 12; int min_images_per_cam = 10; int min_pairs = 8;
  double outlier_factor = 3.0;
};
struct ProfileConfig {
  LineAxis line_axis = LineAxis::Cols; double match_radius_px = 3.0; double plane_reject_sigma = 3.0;
  double ransac_inlier_mm = 0.1; int ransac_iters = 500;
};
struct Config {
  CaptureConfig capture; IoConfig io; BoardConfig board; CalibLimits limits; PeakParams peaks; ProfileConfig profile;
};
// Throws ConfigError naming the file and the key. Missing keys keep defaults; unknown keys are errors.
Config load_config(const std::filesystem::path& file);
}
```
JSON key names = member names; `peaks.method` is `"centroid"|"gauss3"|"auto"`; `profile.line_axis` is `"rows"|"cols"`. `config/scanner.json` contains every key with its default.

`src/laser/peaks.hpp`
```cpp
#pragma once
#include <cmath>
#include <cstdint>
#include <vector>
#include "common/image.hpp"
namespace scanner {
enum class Reason : uint8_t { Ok = 0, NoLaser = 1, Split = 2, Lopsided = 3, TooWide = 4, Saturated = 5 };
enum class PeakMethod { Centroid, Gauss3, Auto };
// Rows: one peak per image row, searched along x (as laserline.py). Cols: one peak per column, searched along y.
enum class LineAxis { Rows, Cols };
// Defaults = laserline.py find_peaks defaults, intensity thresholds x4 for 10-bit.
struct PeakParams {
  double threshold = 160; double min_contrast = 2.0; double second_peak_ratio = 0.5; int split_radius = 40;
  double far_peak_ratio = 0.8; double max_asymmetry = 2.0; double asym_slack = 0.15; int max_run = 40;
  PeakMethod method = PeakMethod::Centroid; double auto_fwhm = 4.0;
  int sat_level = 1023;            // <= 0 disables the clipping check
  double sat_max_fwhm = NAN;       // NaN = use auto_fwhm (Python's None)
};
// One entry per line (row for Rows, column for Cols).
struct Peaks {
  LineAxis axis = LineAxis::Rows;
  std::vector<double> pos;     // sub-pixel position along the search direction, NaN where not Ok
  std::vector<double> value;   // peak height above background, 0 where not Ok
  std::vector<int> width;      // half-maximum run length, 0 where not Ok
  std::vector<int> col;        // integer position of the brightest pixel (all lines)
  std::vector<double> fwhm;    // sub-pixel FWHM, NaN where not Ok
  std::vector<Reason> reason;
  std::vector<uint8_t> clipped; // 1 where the line core reached sat_level (ok & clipped, as Python)
  size_t size() const { return reason.size(); }
};
// laser_on: raw frame. laser_off: background frame or nullptr. Port of oak4dpr laserline.find_peaks.
Peaks find_peaks(const Image16& laser_on, const Image16* laser_off, const PeakParams& p, LineAxis axis);
// Pixel coordinate (x, y) of line i's peak.
inline void peak_pixel(const Peaks& pk, size_t i, double& x, double& y) {
  if (pk.axis == LineAxis::Rows) { x = pk.pos[i]; y = double(i); } else { x = double(i); y = pk.pos[i]; }
}
}
```

`src/geometry/camera_model.hpp`
```cpp
#pragma once
#include <opencv2/core.hpp>
#include <vector>
namespace scanner {
struct CameraModel { cv::Matx33d K = cv::Matx33d::eye(); std::vector<double> dist = std::vector<double>(5, 0.0); cv::Size size{1456, 1088}; };
// X_cam1 = R * X_cam0 + T. Rig frame = cam0.
struct StereoModel { CameraModel cam0, cam1; cv::Matx33d R = cv::Matx33d::eye(); cv::Vec3d T{0, 0, 0}; };
}
```

`src/geometry/rays.hpp`
```cpp
#pragma once
#include <optional>
#include <vector>
#include "geometry/camera_model.hpp"
namespace scanner {
struct Ray { cv::Vec3d o; cv::Vec3d d; };  // d unit length
// Unit ray directions in the camera's own frame for distorted pixel coordinates (cv::undistortPoints).
std::vector<cv::Vec3d> pixel_dirs(const CameraModel& cam, const std::vector<cv::Point2d>& px);
// cam0 ray in the rig frame (origin 0).
Ray cam0_ray(const cv::Vec3d& dir_cam0);
// cam1 ray in the rig frame: o = -R^T T, d = R^T dir.
Ray cam1_ray(const StereoModel& m, const cv::Vec3d& dir_cam1);
// Project a rig-frame point into cam0 or cam1 pixels (with distortion).
cv::Point2d project_cam0(const StereoModel& m, const cv::Vec3d& X);
cv::Point2d project_cam1(const StereoModel& m, const cv::Vec3d& X);
struct Triangulated { cv::Vec3d X; double gap_mm; };
// Midpoint method. nullopt if the rays are near parallel (1 - (a.d.b.d)^2 < 1e-12) or the point is behind either camera.
std::optional<Triangulated> triangulate_midpoint(const Ray& a, const Ray& b);
}
```

`src/geometry/plane.hpp`
```cpp
#pragma once
#include <cstdint>
#include <optional>
#include <vector>
#include "geometry/rays.hpp"
namespace scanner {
// n.X = d, |n| = 1, rig frame, mm.
struct Plane { cv::Vec3d n{0, 0, 1}; double d = 0; double rms_mm = 0; int n_points = 0; };
double signed_distance(const Plane& p, const cv::Vec3d& X);
// nullopt if |n.d| < 1e-9 or the hit is behind the ray origin.
std::optional<cv::Vec3d> intersect(const Ray& r, const Plane& p);
// Least-squares plane through points (SVD of centered points). Requires >= 3 points.
Plane fit_plane_lsq(const std::vector<cv::Vec3d>& pts);
struct PlaneFit { Plane plane; std::vector<int> inliers; };
// RANSAC with 3-point samples, then LSQ on inliers. Deterministic for a given seed. nullopt if < 3 points or no model.
std::optional<PlaneFit> fit_plane_ransac(const std::vector<cv::Vec3d>& pts, double inlier_mm, int iters, uint64_t seed = 1);
}
```

`src/geometry/ply.hpp`
```cpp
#pragma once
#include <filesystem>
#include <vector>
#include <opencv2/core.hpp>
namespace scanner {
struct ProfilePoint { cv::Vec3f X; float weight; uint8_t source; };  // source: 1 = one camera, 2 = both
// Binary little-endian PLY: float x y z, float weight, uchar source. Writes a valid file for 0 points.
void write_ply(const std::filesystem::path& file, const std::vector<ProfilePoint>& pts);
std::vector<ProfilePoint> read_ply(const std::filesystem::path& file);   // for tests
}
```

`src/profile/profile.hpp`
```cpp
#pragma once
#include <array>
#include <optional>
#include <vector>
#include "common/config.hpp"
#include "geometry/camera_model.hpp"
#include "geometry/plane.hpp"
#include "geometry/ply.hpp"
#include "laser/peaks.hpp"
namespace scanner {
struct ProfileStats {
  std::array<int, 6> reasons_cam0{}, reasons_cam1{};   // count per Reason
  int two_cam = 0, one_cam0 = 0, one_cam1 = 0, rejected_plane = 0, unmatched = 0;
  double plane_drift_mm = 0;   // mean signed distance of two-camera points to the plane; 0 if none or no plane
  double gap_mean_mm = 0;      // mean midpoint gap of two-camera points; 0 if none
};
struct ProfileResult { std::vector<ProfilePoint> points; ProfileStats stats; };
// Spec 5.8. With a plane: partner search by plane prediction, one-camera points via ray∩plane (weight /1.96).
// Without a plane: epipolar partner search, two-camera points only.
// Weight of a two-camera point = 1 / max(0.5*(fwhm0+fwhm1), 1)^2; one-camera = 1 / max(fwhm,1)^2 / 1.96.
ProfileResult build_profile(const StereoModel& m, const std::optional<Plane>& plane,
                            const Peaks& p0, const Peaks& p1, const ProfileConfig& cfg);
// Writes <dir>/stepKKK.ply and <dir>/stepKKK.json (stats; finite numbers only).
void write_profile(const std::filesystem::path& dir, int step, const ProfileResult& r, double elapsed_ms);
}
```

`src/calib/board.hpp`
```cpp
#pragma once
#include <string>
#include <vector>
#include <opencv2/core.hpp>
#include "common/config.hpp"
#include "common/image.hpp"
namespace scanner {
struct Detection {
  std::vector<int> ids; std::vector<cv::Point2f> corners;   // ChArUco corners
  int markers = 0;                                          // ArUco markers found
};
// img: 8-bit grayscale. Uses cv::aruco::CharucoDetector; legacy pattern from cfg.
Detection detect_charuco(const cv::Mat& img8, const BoardConfig& cfg);
// Object points (mm, z = 0) for the given ChArUco ids, x scaled by square_x_mm, y by square_y_mm.
std::vector<cv::Point3f> object_points(const BoardConfig& cfg, const std::vector<int>& ids);
// 10-bit Image16 -> 8-bit cv::Mat (value >> 2).
cv::Mat to_gray8(const Image16& img);
}
```

`src/calib/calibrate.hpp`
```cpp
#pragma once
#include <string>
#include <utility>
#include <vector>
#include "calib/board.hpp"
#include "geometry/camera_model.hpp"
namespace scanner {
struct ViewReport { std::string name; int corners0 = 0, corners1 = 0, markers0 = 0, markers1 = 0;
                    double err0 = -1, err1 = -1, err_stereo = -1; bool used0 = false, used1 = false, used_pair = false; std::string note; };
struct CalibResult {
  StereoModel model; double rms0 = 0, rms1 = 0, rms_stereo = 0; double baseline_mm = 0, axis_angle_deg = 0;
  double coverage0 = 0, coverage1 = 0; std::vector<ViewReport> views; std::vector<std::string> warnings;
};
struct CalibInput { std::string name; cv::Mat img0, img1; };   // 8-bit grayscale
// Spec 5.9. Throws CalibError (message lists counts) if fewer than limits.min_images_per_cam / min_pairs usable;
// the partial result is still available via the out-parameter for the report.
CalibResult calibrate_stereo(const std::vector<CalibInput>& views, const BoardConfig& board,
                             const CalibLimits& limits, CalibResult* partial_on_error = nullptr);
std::string format_report(const CalibResult& r);
}
```

`src/calib/calib_file.hpp`
```cpp
#pragma once
#include <filesystem>
#include <optional>
#include <string>
#include "common/config.hpp"
#include "geometry/camera_model.hpp"
#include "geometry/plane.hpp"
namespace scanner {
struct CalibFile {
  int version = 1; std::string created, software_version; BoardConfig board; StereoModel model;
  double rms0 = 0, rms1 = 0, rms_stereo = 0, baseline_mm = 0, axis_angle_deg = 0;
  std::optional<Plane> laser_plane; std::string plane_date;
};
void save_calib(const std::filesystem::path& file, const CalibFile& c);   // keeps an existing file as calib_<timestamp>.json
CalibFile load_calib(const std::filesystem::path& file);                  // throws CalibError naming the file
}
```

`src/calib/synthetic.hpp`
```cpp
#pragma once
#include <opencv2/core.hpp>
#include "common/config.hpp"
#include "geometry/camera_model.hpp"
namespace scanner {
// Render the ChArUco board as seen by cam (with distortion), board pose rvec/tvec (mm) in the camera frame.
// 8-bit, white board on black background, optional Gaussian noise sigma (grey levels). For tests.
cv::Mat render_charuco(const BoardConfig& board, const CameraModel& cam, const cv::Vec3d& rvec, const cv::Vec3d& tvec,
                       double noise_sigma = 0.0, uint64_t seed = 1);
}
```

`src/camera/frame.hpp`
```cpp
#pragma once
#include <cstdint>
#include "common/image.hpp"
namespace scanner {
struct Frame { int cam = 0; int64_t ts_ns = 0; uint32_t sequence = 0; Image16 img; };
struct StereoPair { Frame f0, f1; int64_t dt_ns() const { return f1.ts_ns - f0.ts_ns; } };
}
```

`src/camera/camera.hpp`
```cpp
#pragma once
#include <chrono>
#include <optional>
#include <string>
#include "camera/frame.hpp"
namespace scanner {
struct CameraSettings { double gain = 1.0; int buffers = 8; };
// One triggered camera. Frames arrive only when the trigger pulses.
class Camera {
public:
  virtual ~Camera() = default;
  virtual std::string id() const = 0;
  virtual void start(const CameraSettings& s) = 0;   // throws HardwareError
  virtual void stop() = 0;                           // idempotent, noexcept in practice
  // Next completed frame or nullopt on timeout. Throws HardwareError if the camera entered an error state.
  virtual std::optional<Frame> wait_frame(std::chrono::milliseconds timeout) = 0;
  virtual void flush() = 0;                          // drop all queued frames
};
}
```

`src/stereo/pairer.hpp`
```cpp
#pragma once
#include <cstdint>
#include <deque>
#include <optional>
#include "camera/frame.hpp"
namespace scanner {
struct PairerStats { int pairs = 0; int dropped0 = 0, dropped1 = 0; int64_t max_abs_dt_ns = 0; };
// Pairs frames from cam0/cam1 whose timestamps differ by <= tolerance. When the queue heads do not match,
// the older head is dropped and counted.
class Pairer {
public:
  explicit Pairer(int64_t tolerance_ns);
  void push(Frame f);                 // f.cam selects the queue
  std::optional<StereoPair> pop();    // next pair if available
  const PairerStats& stats() const { return stats_; }
  void reset();
private:
  int64_t tol_; std::deque<Frame> q0_, q1_; PairerStats stats_;
};
}
```

`src/io/pulse_source.hpp`
```cpp
#pragma once
#include <filesystem>
#include <string>
namespace scanner {
class PulseSource {
public:
  virtual ~PulseSource() = default;
  // Active-low pulses: low time = exposure_us - 14.26, period = 1e6/fps. Throws HardwareError if exposure >= period - 100 us.
  virtual void start(double fps, double exposure_us) = 0;
  virtual void stop() = 0;   // idempotent
};
// Linux sysfs PWM. Finds pwmchipN whose 'device' link resolves to a path ending in device_suffix.
class SysfsPwm : public PulseSource {
public:
  SysfsPwm(std::filesystem::path sysfs_root, std::string device_suffix, int channel);
  ~SysfsPwm() override;      // stops
  void start(double fps, double exposure_us) override;
  void stop() override;
  std::filesystem::path channel_dir() const;   // for status / tests
private:
  std::filesystem::path chip_; int channel_; bool running_ = false;
};
}
```

`src/io/output_pin.hpp`
```cpp
#pragma once
#include <memory>
#include <string>
namespace scanner {
class OutputPin {
public:
  virtual ~OutputPin() = default;
  virtual void set(bool on) = 0;
  virtual bool get() const = 0;
};
class FakePin : public OutputPin {
public:
  void set(bool on) override { state_ = on; ++writes_; }
  bool get() const override { return state_; }
  int writes() const { return writes_; }
private:
  bool state_ = false; int writes_ = 0;
};
// libgpiod v2 line on the chip whose label equals chip_label; initial state off. Only built with SCANNER_WITH_GPIOD.
std::unique_ptr<OutputPin> make_gpiod_pin(const std::string& chip_label, int line, const std::string& consumer);
}
```

`src/io/trigger_mode.hpp`
```cpp
#pragma once
#include <filesystem>
namespace scanner {
// Reads /sys/module/imx296/parameters/trigger_mode. Returns false if the file is missing.
bool trigger_mode_enabled(const std::filesystem::path& param);
// Writes 1 if it is 0. Throws HardwareError with a hint (modprobe option, permissions) if missing or not writable.
void ensure_trigger_mode(const std::filesystem::path& param);
}
```

`src/storage/session.hpp`
```cpp
#pragma once
#include <filesystem>
#include <string>
#include "camera/frame.hpp"
#include "common/config.hpp"
namespace scanner {
enum class FrameType { Calib, LaserOn, LaserOff, Marker, Snapshot };
const char* to_string(FrameType t);   // "calib", "laser_on", "laser_off", "marker", "snapshot"
struct PairMeta { FrameType type = FrameType::Calib; int step = -1; int index = 0; double exposure_us = 0, gain = 0, fps = 0; };
class Session {
public:
  // Creates <root>/<YYYY-MM-DD_HHMM>_<name>/session.json and writes <root>/../current_session.
  static Session create(const std::filesystem::path& root, const std::string& name, const Config& cfg, const std::string& software_version);
  static Session open(const std::filesystem::path& dir);
  static Session current(const std::filesystem::path& root);       // throws CaptureError if none
  const std::filesystem::path& dir() const { return dir_; }
  // Writes NNNN_<type>[_stepKKK]_<index>/{cam0.png,cam1.png,pair.json}; NNNN increments. Returns the folder.
  std::filesystem::path save_pair(const StereoPair& p, const PairMeta& m);
private:
  explicit Session(std::filesystem::path dir);
  std::filesystem::path dir_;
};
void write_png16(const std::filesystem::path& file, const Image16& img);   // values unchanged (0..1023)
Image16 read_png16(const std::filesystem::path& file);
double free_space_gb(const std::filesystem::path& p);
}
```
Folder naming: `0001_calib_0`, `0002_laser_on_step003_0`, `0003_laser_off_step003_0`, `0004_marker_step003_0`.

`src/capture/capture_controller.hpp`
```cpp
#pragma once
#include <functional>
#include <vector>
#include "camera/camera.hpp"
#include "common/config.hpp"
#include "io/output_pin.hpp"
#include "io/pulse_source.hpp"
#include "stereo/pairer.hpp"
#include "storage/session.hpp"
namespace scanner {
struct GrabResult { std::vector<StereoPair> pairs; PairerStats stats; };
class CaptureController {
public:
  CaptureController(Camera& cam0, Camera& cam1, PulseSource& pulses, OutputPin& laser, OutputPin& led, const CaptureConfig& cfg);
  ~CaptureController();   // all off
  void start_cameras();   // starts both cameras (gain from cfg)
  // Starts pulses, collects n pairs, stops pulses. Throws CaptureError after 2n+5 pulse periods without n pairs,
  // or naming the camera that delivered nothing within frame_timeout_ms. Laser/LED states are not changed here.
  GrabResult grab(int n);
  StereoPair snapshot(bool laser, bool led);
  std::filesystem::path calib_pair(Session& s);
  // N laser-on, N laser-off, N LED pairs (N = cfg.frames_per_set unless n > 0). Returns saved folders.
  std::vector<std::filesystem::path> stop_set(Session& s, int step, int n = 0);
  void all_off() noexcept;   // laser off, LED off, pulses stopped
private:
  Camera &c0_, &c1_; PulseSource& pulses_; OutputPin &laser_, &led_; CaptureConfig cfg_;
};
}
```

---

### Task 3: Laser peak finder (port of `laserline.py`) with golden tests

**Files:**
- Replace stub: `firmware/scanner/src/laser/peaks.cpp`
- Create: `firmware/scanner/tests/golden/gen_peaks_golden.py`, `firmware/scanner/tests/data/peaks/*` (generated)
- Test: `firmware/scanner/tests/laser/test_peaks.cpp`
- Read: `oak4dpr/src/oak_scanner/laserline.py` (`find_peaks`, `_gauss3`), spec §5.7

**Interfaces:**
- Consumes: `laser/peaks.hpp`, `common/image.hpp` (Task 2).
- Produces: `find_peaks()` exactly as declared.

- [ ] **Step 1: Golden generator.** `gen_peaks_golden.py` (run with `oak4dpr/.venv/bin/python firmware/scanner/tests/golden/gen_peaks_golden.py`; it inserts `oak4dpr/src` on `sys.path` and imports `oak_scanner.laserline`). It writes, per case, `tests/data/peaks/<case>_on.pgm`, optional `<case>_off.pgm` (16-bit binary PGM, maxval 1023, big-endian), and `<case>.json` with the params used and the outputs `pos` (null for NaN), `reason`, `fwhm`, `width`, `col`, `clipped`. Images are 200 lines × 300 px, `uint16`, Rows axis (as Python). Cases (seeded RNG):
  - `gauss_w{1.5,3,5,8}`: Gaussian line, center varying per row with fractional offsets, amplitude 700, background 40, noise σ = 4;
  - `clipped_w{2,7}`: amplitude 1400 clipped at 1023;
  - `split`: second line 25 px away at 0.7× amplitude in half the rows;
  - `lopsided`: one-sided shoulder;
  - `dark`: amplitude 100 (below threshold) → NoLaser;
  - `with_background`: a laser-off frame with a bright gradient subtracted;
  - `method_gauss3_w2`, `method_auto_w2`, `method_auto_w6`.
  All cases call Python with `threshold=160` and the other defaults (Python's `sat_level="auto"` → 1023 for these `uint16` images).
- [ ] **Step 2: Failing test** `test_peaks.cpp`: a helper loads each `<case>.json` + PGMs (`cv::imread(..., IMREAD_UNCHANGED)` → `Image16`), runs `find_peaks` with the JSON params on `LineAxis::Rows`, and asserts per line: `reason` equal; where Ok, `|pos − py| < 0.01` and `|fwhm − py| < 0.01`; `width`, `col`, `clipped` equal. Plus: `TEST(Peaks, ColsAxisEqualsTransposedRows)` — transpose an image, run Cols, compare with Rows on the original; `TEST(Peaks, AllDarkGivesNoLaserEverywhere)`; `TEST(Peaks, LineAtImageEdgeIsNoLaser)` (peak in column 1).
- [ ] **Step 3: Run** `BUILD_DIR=build-t3 firmware/scanner/docker/build.sh test` → FAIL.
- [ ] **Step 4: Implement `peaks.cpp`** as a faithful per-line port of the vectorized Python (same order of operations, float32 intensities like Python's `astype(np.float32)` where results depend on it; median via `std::nth_element` matching `np.median` for even counts = mean of the two middle values). For `LineAxis::Cols`, read the column into a scratch buffer and run the same per-line routine. `_gauss3`: port exactly, including its fallback.
- [ ] **Step 5: Run** tests → PASS. If a case differs, fix C++ (Python is the reference), never the golden data.
- [ ] **Step 6: Benchmark test** `TEST(Peaks, FullFrameTiming)` — 1456 × 1088 synthetic frame, Cols axis; prints the time; asserts < 100 ms (container on the Mac; the Pi number is measured later).
- [ ] **Step 7: Checkpoint.**

---

### Task 4: Geometry and per-stop profiles

**Files:**
- Replace stubs: `src/geometry/{rays.cpp,plane.cpp,ply.cpp}`, `src/profile/profile.cpp`
- Create: `tests/support/synthetic_rig.hpp` (+ `.cpp`) — shared test helper
- Test: `tests/geometry/{test_rays.cpp,test_plane.cpp,test_ply.cpp}`, `tests/profile/test_profile.cpp`
- Read: spec §5.8, `firmware/docs/research/calibration_and_triangulation.md`

**Interfaces:**
- Consumes: headers from Task 2 (`rays.hpp`, `plane.hpp`, `ply.hpp`, `profile.hpp`, `peaks.hpp` types only — do not call `find_peaks`; build `Peaks` structs directly in tests).
- Produces: implementations; `tests/support/synthetic_rig.hpp` with
  ```cpp
  namespace scanner::test {
  // Two cameras 60 deg apart, each 30 deg from the laser plane, 239 mm to the origin; 4 mm lens on 3.45 um pixels
  // (fx = fy = 1159.4, cx = 727.5, cy = 543.5), small distortion k1 = -0.05. Rig frame = cam0. Plane passes through the aim point.
  struct SyntheticRig { StereoModel model; Plane plane; cv::Vec3d aim_point; };
  SyntheticRig make_rig(bool distortion = true);
  // Points on the laser plane (a vertical line of a cylinder of radius r around the aim point's vertical axis), mm.
  std::vector<cv::Vec3d> plane_points(const SyntheticRig& rig, int n, double half_height_mm = 80);
  // Peaks for one camera from rig points: one peak per line nearest to each projected point, fwhm = 3.
  Peaks peaks_from_points(const SyntheticRig& rig, int cam, const std::vector<cv::Vec3d>& X, LineAxis axis, double noise_px = 0, uint64_t seed = 1);
  }
  ```

- [ ] **Step 1: Failing tests.**
  - `test_rays.cpp`: `pixel_dirs` of `project_cam0(X)` is parallel to `X` (angle < 1e-9 rad), with distortion; `cam1_ray` origin equals `-R^T T`; `triangulate_midpoint` of two exact rays returns the point within 1e-9 mm and gap ≈ 0; parallel rays → nullopt; a point behind a camera → nullopt.
  - `test_plane.cpp`: `intersect` exact; ray parallel to plane → nullopt; `fit_plane_lsq` recovers a known plane from noisy points (σ 0.01 mm, 1000 pts) within 1e-3 in normal and 0.01 mm in d; `fit_plane_ransac` with 30% outliers recovers it and the inlier set contains ≥ 95% of the true inliers; same seed → same result; < 3 points → nullopt.
  - `test_ply.cpp`: round trip of 3 points; 0 points writes a header-only file that `read_ply` returns as empty; header text exactly `ply\nformat binary_little_endian 1.0\nelement vertex N\nproperty float x\nproperty float y\nproperty float z\nproperty float weight\nproperty uchar source\nend_header\n`.
  - `test_profile.cpp`: with the synthetic rig and plane, no noise, both cameras' peaks from the same 200 points → 200 two-camera points within 1e-6 mm of the truth, `plane_drift_mm` ≈ 0; with cam1 peaks removed for half the points → those come back as one-camera points (on the plane, exact) with weight = two-camera weight / 1.96; without a plane (`nullopt`) → epipolar matching gives the two-camera points, no one-camera points; a cam1 peak displaced 5 px → `unmatched` counted, no wrong point; a two-camera point 1 mm off the plane with `plane.rms_mm = 0.02` → `rejected_plane`; **all lines NoLaser → empty points, zero stats, `write_profile` gives a valid empty PLY and JSON without NaN/inf**.
- [ ] **Step 2: Run** `BUILD_DIR=build-t4 … test` → FAIL.
- [ ] **Step 3: Implement.**
  - `pixel_dirs`: `cv::undistortPoints(px, out, K, dist)` → normalized (x, y, 1), normalize.
  - `project_cam*`: `cv::projectPoints` with rvec from `R` for cam1.
  - `triangulate_midpoint`: formula from the research note; check `s > 0` and `t > 0`.
  - `fit_plane_lsq`: centroid + `cv::SVD` of the 3×3 scatter; smallest singular vector; `d = n·c`; orient `n` so that `d >= 0`; `rms_mm` over the input points.
  - `fit_plane_ransac`: `std::mt19937_64(seed)`, sample 3 distinct indices, skip degenerate (|cross| < 1e-9), count inliers, keep best, refit LSQ on inliers, recompute inliers once.
  - `build_profile` with plane: for each Ok cam0 line → ray → hit plane → `project_cam1` → candidate cam1 lines `round(line)±1` (line coordinate per axis) whose Ok peak lies within `match_radius_px` (2D pixel distance) → nearest. Matched → triangulate; reject if `|signed_distance| > plane_reject_sigma * max(plane.rms_mm, 0.01)`. Unmatched cam0 → one-camera point. cam1 Ok lines not used by any match → one-camera point via its ray ∩ plane. Without plane: epipolar — undistort all Ok cam1 peaks to normalized coords; for each cam0 normalized point `x0`, line `l = E x0` with `E = [T]x R`; pixel distance ≈ `|l·x1| / sqrt(l0²+l1²) * fx1`; exactly one candidate within `match_radius_px` → triangulate; else `unmatched`.
  - `write_profile`: `stepKKK.ply` via `write_ply`; JSON with stats, reason names, `elapsed_ms`; any non-finite double written as `null`.
- [ ] **Step 4: Run** tests → PASS.
- [ ] **Step 5: Noise test** `TEST(Profile, NoiseMatchesExpectation)`: peaks with 0.1 px noise → depth error RMS of two-camera points along the plane normal direction between 0.005 and 0.1 mm (sanity bound; print the value).
- [ ] **Step 6: Checkpoint.**

---

### Task 5: Calibration (ChArUco, camera, stereo, laser plane fit, calib.json)

**Files:**
- Replace stubs: `src/calib/{board.cpp,calibrate.cpp,calib_file.cpp,synthetic.cpp,plane_fit.cpp}` (header `plane_fit.hpp` comes from Task 2)
- Test: `tests/calib/{test_board.cpp,test_synthetic.cpp,test_calibrate.cpp,test_calib_file.cpp,test_plane_fit.cpp}`
- Read: `firmware/docs/research/calibration_and_triangulation.md`, spec §5.9

**Interfaces:**
- Consumes: Task 2 headers; `build_profile`, `fit_plane_ransac` (implemented by Task 4 in parallel; stubs throw until then). If Task 4 hasn't landed when Task 5 finishes, `test_plane_fit.cpp` may fail with `not implemented` only — report it; it is re-run in Wave 3.
- Produces: implementations of `board.hpp`, `calibrate.hpp`, `calib_file.hpp`, `synthetic.hpp`, `plane_fit.hpp` (Task 2 writes this header verbatim):
  ```cpp
  #pragma once
  #include <optional>
  #include <string>
  #include <vector>
  #include "common/config.hpp"
  #include "geometry/camera_model.hpp"
  #include "geometry/plane.hpp"
  #include "laser/peaks.hpp"
  namespace scanner {
  struct PlaneFitReport { Plane plane; double inlier_share = 0; int n_points = 0; std::vector<double> bin_mean_mm; bool smile_warning = false; std::string text; };
  // Two-camera points from epipolar-matched peaks of many stops (no plane yet), then RANSAC + LSQ (spec 5.9).
  // Throws CalibError if fewer than 100 points.
  PlaneFitReport fit_laser_plane(const StereoModel& m, const std::vector<std::pair<Peaks, Peaks>>& stops, const ProfileConfig& cfg);
  }
  ```
  `fit_laser_plane` calls `build_profile(m, std::nullopt, p0, p1, cfg)` for each stop and fits the union of the two-camera points.

- [ ] **Step 1: Failing tests.**
  - `test_synthetic.cpp`: `render_charuco` at a frontal pose; `detect_charuco` finds all 70 corners; detected corners match `cv::projectPoints(object_points(...))` within 0.3 px.
  - `test_board.cpp`: `object_points` with `square_x_mm=22.0, square_y_mm=22.1` scales y only; **legacy mismatch**: render with `legacy_pattern=true`, detect with `false` → `markers > 0` and `corners.size() == 0` (and `calibrate_stereo` reports the warning text containing `legacy`); a blank image → 0 markers, 0 corners.
  - `test_calibrate.cpp`: synthetic rig (same numbers as Task 4's `make_rig`, written locally in the test to keep Task 5 independent); 25 board poses (tilts ±40°, spread over the view) rendered for both cameras with noise σ 1 → `calibrate_stereo` recovers fx within 0.5%, cx within 2 px, k1 within 0.02, baseline within 0.5 mm, axis angle within 0.3°, rms < 0.3 px; with 5 views only → `CalibError` and `partial_on_error->views.size() == 5`; one view with corrupted corners (rendered with a different pose for cam1) is dropped as an outlier (`used_pair == false`, note says outlier).
  - `test_calib_file.cpp`: round trip of all fields incl. `laser_plane`; saving over an existing file keeps the old one as `calib_*.json`; loading a missing file throws `CalibError` naming the path; loading a file without `laser_plane` gives `nullopt`.
  - `test_plane_fit.cpp`: peaks from a synthetic rig on a plane (build `Peaks` from projected points, as in Task 4's helper but local) for 5 stops → plane recovered within 0.01 mm / 1e-4 normal; < 100 points → `CalibError`; a bent line (quadratic along the line, 0.1 mm) → `smile_warning == true`.
- [ ] **Step 2: Run** `BUILD_DIR=build-t5 … test` → FAIL.
- [ ] **Step 3: Implement.**
  - `detect_charuco`: `cv::aruco::CharucoBoard({cols, rows}, square_x_mm, square_x_mm*marker_ratio, getPredefinedDictionary(name→enum))`, `setLegacyPattern(cfg.legacy_pattern)`, `CharucoDetector::detectBoard`, also return marker count.
  - `object_points`: `board.getChessboardCorners()[id]`, then `x *= square_x/square_x`(1) and `y *= square_y_mm/square_x_mm`.
  - `render_charuco`: render `generateImage` at ≥ 8 px/mm; for each output pixel: `undistortPoints` (normalized) → ray → intersect board plane (pose) → board mm → render pixel → `cv::remap` (build maps once per call; vectorize by undistorting all pixels in one call). Background 0, board white 230, black 20; add noise; clamp.
  - `calibrate_stereo`: detect per view; per camera `calibrateCamera` (5 coeffs) on views with ≥ `min_corners`; per-view errors via `projectPoints`; drop views > `outlier_factor` × median and refit once; stereo on views where both cameras share ≥ `min_corners` ids (intersection), `stereoCalibrate(..., CALIB_FIX_INTRINSIC)` with the per-view-errors overload; same outlier rule; `baseline_mm = norm(T)`; `axis_angle_deg` = angle between cam0 z axis and `R^T`·z; coverage = share of a 4×4 grid of cells containing a used corner; warnings per `CalibLimits`, plus `"markers found but no ChArUco corners in N images: check legacy_pattern"`.
  - `format_report`: the text described in spec §5.9.
  - `calib_file.cpp`: nlohmann JSON; matrices as row-major arrays.
- [ ] **Step 4: Run** tests → PASS.
- [ ] **Step 5: Checkpoint** — report the recovered-vs-true numbers from `test_calibrate`.

---

### Task 6: IO, pairing, storage, capture controller (with fakes)

**Files:**
- Replace stubs: `src/io/{sysfs_pwm.cpp,trigger_mode.cpp,gpiod_pin.cpp}`, `src/stereo/pairer.cpp`, `src/storage/session.cpp`, `src/capture/capture_controller.cpp`
- Create: `src/camera/fake_camera.hpp`, `src/camera/fake_camera.cpp`, `src/io/fake_pulse_source.hpp` (+ `.cpp`)
- Test: `tests/io/{test_sysfs_pwm.cpp,test_trigger_mode.cpp}`, `tests/stereo/test_pairer.cpp`, `tests/storage/test_session.cpp`, `tests/capture/test_capture_controller.cpp`
- Read: spec §5.2–5.6, `firmware/docs/research/libcamera_dual_raw_capture.md`

**Interfaces:**
- Consumes: Task 2 headers.
- Produces: implementations, plus fakes used by Task 7 tests:
  ```cpp
  // camera/fake_camera.hpp
  namespace scanner {
  // A FakeRig delivers one frame to each attached FakeCamera per pulse (driven by FakePulseSource::pulse()).
  class FakeCamera : public Camera {
  public:
    explicit FakeCamera(int cam_index, std::string id = "fake");
    std::string id() const override; void start(const CameraSettings&) override; void stop() override;
    std::optional<Frame> wait_frame(std::chrono::milliseconds timeout) override; void flush() override;
    void deliver(Frame f);                 // called by the rig
    void set_drop_every(int n);            // drop every n-th frame (0 = never)
    void set_dead(bool dead);              // never delivers
    void set_throw_after(int frames);      // wait_frame throws HardwareError after this many frames (-1 = never)
    void set_image_source(std::function<Image16(int pulse, bool laser, bool led)> f);
    bool started() const;
  };
  class FakePulseSource : public PulseSource {
  public:
    FakePulseSource(FakeCamera& c0, FakeCamera& c1, const OutputPin& laser, const OutputPin& led);
    void start(double fps, double exposure_us) override;  // spawns a thread pulsing at fps until stop()
    void stop() override;
    bool running() const; int pulses() const;
    int64_t skew_ns = 20000;              // cam1 timestamp offset
  };
  }
  ```

- [ ] **Step 1: Failing tests.**
  - `test_sysfs_pwm.cpp` (fake sysfs tree in a temp dir: `pwmchip0/device -> ../../devices/platform/axi/1000120000.pcie/1f00080000.pwm`, `pwmchip2/device -> …/1f00098000.pwm`, each with `export`, `npwm`; the test pre-creates `pwm2/{period,duty_cycle,polarity,enable}` because no kernel creates them): picks `pwmchip2`; `start(10, 2000)` writes `period=100000000`, `duty_cycle=1985740` (ns, = (2000−14.26) µs), `polarity=inversed`, `enable=1` (order: disable, polarity, period, duty, enable); `stop()` writes `enable=0`; exposure ≥ period − 100 µs throws; no matching chip throws `HardwareError` listing the chips found.
  - `test_trigger_mode.cpp`: file "1" → enabled; "0" → `ensure` writes "1"; missing file → `HardwareError` mentioning `options imx296 trigger_mode=1`.
  - `test_pairer.cpp`: in-order matching pairs; tolerance boundary (= tol pairs, tol+1 ns doesn't); cam1 missing one frame → older cam0 dropped, `dropped0 == 1`, following frames still pair; `max_abs_dt_ns` tracked; interleaved arrival order (cam1 before cam0) pairs.
  - `test_session.cpp`: `create` makes the folder, `session.json` with name/version/config and `current_session`; `save_pair` writes `0001_calib_0/{cam0.png,cam1.png,pair.json}` and the next is `0002_…`; `read_png16(write_png16(img))` identical incl. value 1023; `pair.json` has `dt_us`, `type`, `step`; `current()` with no session → `CaptureError`.
  - `test_capture_controller.cpp`: `grab(3)` with fakes → 3 pairs, pulses stopped after; `stop_set(s, 4, 2)` → 6 folders in order laser_on×2, laser_off×2, marker×2 and the laser pin was on exactly during laser_on frames (the fake image source records `laser` per pulse; assert from the saved images' pixel value encoding); **cam1 drops every 3rd frame → still 3 pairs or CaptureError within 2n+5 periods (never hangs; test timeout 5 s)**; **dead cam1 → CaptureError mentioning "cam1"**; **camera throws mid-`stop_set` → exception propagates, laser and LED are off and pulses stopped afterward**; free space below `min_free_gb` (set it to 1e9) → `calib_pair` throws before pulsing.
- [ ] **Step 2: Run** `BUILD_DIR=build-t6 … test` → FAIL.
- [ ] **Step 3: Implement.**
  - `SysfsPwm`: resolve `device` with `std::filesystem::canonical`/`read_symlink` and match the suffix; export the channel if `pwmN/` is missing (write N to `export`, wait up to 1 s for the dir); nanoseconds integers; `stop()` idempotent.
  - `gpiod_pin.cpp` (libgpiod v2 C API): iterate `/dev/gpiochip*`, open, compare `gpiod_chip_info_get_label` to `chip_label`; request one output line, initial inactive; `set` → `gpiod_line_request_set_value`. Destructor sets off and releases.
  - `Pairer`: as the header comment; drop the older head when |dt| > tol.
  - `Session`: names per Task 2; `write_png16` via `cv::imwrite` of a `CV_16UC1` Mat (PNG, compression 1); `free_space_gb` via `std::filesystem::space`.
  - `CaptureController::grab`: `flush()` both; `pairer.reset()`; `pulses.start(fps, exposure)`; loop: `wait_frame` on each camera with `frame_timeout_ms` (cam that times out with zero frames so far → `CaptureError("no frames from camN: check trigger wiring / trigger mode")`), push to pairer, pop pairs until n; stop when pulses sent exceed `2n+5` (track elapsed time ≥ (2n+5)/fps) → `CaptureError` with stats; always `pulses.stop()` (scope guard). `stop_set`: for each block set pins (only while pulses are stopped), grab, save with `PairMeta`; a scope guard calls `all_off()` on any exit. `calib_pair` / `snapshot` similar. Check free space before pulsing.
  - `FakeCamera`/`FakePulseSource`: thread-safe queue + condition variable; timestamps from a monotonic counter `pulse * 1e9/fps` (+ `skew_ns` for cam1); image from the source function (default: constant image whose value encodes `laser*1 + led*2` in pixel (0,0)).
- [ ] **Step 4: Run** tests → PASS (run 5 times to check for flakiness: `ctest --repeat until-fail:5 -R Capture`).
- [ ] **Step 5: Checkpoint.**

---

### Task 7: libcamera cameras, CLI commands, hardware checklist

**Files:**
- Create: `src/camera/libcamera_system.hpp`, `src/camera/libcamera_system.cpp`, `src/camera/libcamera_camera.hpp`, `src/camera/libcamera_camera.cpp`
- Create: `src/cli/{commands.hpp,cmd_status.cpp,cmd_snapshot.cpp,cmd_session.cpp,cmd_capture.cpp,cmd_calibrate.cpp,cmd_fit_plane.cpp,cmd_profile.cpp,hardware.hpp,hardware.cpp,signals.hpp,signals.cpp}`; modify `src/cli/main.cpp`
- Create: `firmware/scanner/tools/hw_check.sh`
- Test: `tests/cli/{test_signals.cpp,test_cmd_offline.cpp}`
- Read: `firmware/docs/research/libcamera_dual_raw_capture.md` (skeleton), spec §5.1–5.2, §6

**Interfaces:**
- Consumes: everything from Tasks 2–6.
- Produces:
  ```cpp
  // camera/libcamera_system.hpp — only with SCANNER_WITH_LIBCAMERA
  namespace scanner {
  class LibcameraSystem {   // owns the CameraManager; setenv(LIBCAMERA_RPI_CONFIG_FILE) before start
  public:
    explicit LibcameraSystem(const std::string& libcamera_config_file);
    ~LibcameraSystem();
    std::vector<std::string> camera_ids() const;
    // Opens the camera whose id contains id_match; throws HardwareError listing available ids.
    std::unique_ptr<Camera> open(const std::string& id_match, int cam_index);
  };
  }
  // cli/hardware.hpp
  namespace scanner {
  struct Hardware { std::unique_ptr<Camera> cam0, cam1; std::unique_ptr<PulseSource> pulses; std::unique_ptr<OutputPin> laser, led; };
  Hardware open_hardware(const Config& cfg);   // ensure_trigger_mode, cameras, PWM, pins
  }
  // cli/signals.hpp
  namespace scanner {
  // Installs SIGINT/SIGTERM handlers that call the registered cleanup once, then re-raise the default action.
  void install_cleanup_on_signal(std::function<void()> cleanup);
  }
  ```
- [ ] **Step 1: `LibcameraCamera`** following the research skeleton: `generateConfiguration({StreamRole::Raw})`; `sensorConfig` bitDepth 10, outputSize 1456×1088; `pixelFormat = formats::R16`, size 1456×1088, `bufferCount = settings.buffers`; validate → `Invalid` throws, final format ≠ R16 throws with the format name; `FrameBufferAllocator`; mmap per the `image.cpp` pattern; `requestCompleted` → push `{Request*, SensorTimestamp, sequence}` to a mutex queue (cancelled while running → error flag); `wait_frame` pops, DMA-buf sync START/END, `from_r16(…, stride)`, requeues with `ReuseBuffers`, returns `Frame`; start controls `ExposureTimeMode=Manual`, `AnalogueGainMode=Manual`, `AnalogueGain=gain` (if a control id isn't available in the installed libcamera, fall back to `AeEnable=false`). Compiles in the container (it has `libcamera-dev`); no runtime test on the Mac.
- [ ] **Step 2: CLI commands** (spec §5.1), each loading config first (ConfigError → one line, exit 3):
  - `status`: trigger mode param, libcamera camera ids and which matched cam0/cam1, PWM chip found, GPIO chip found, free space, `calib.json` present + plane present, version. Never throws: each line OK/FAIL; exit 0 if all OK else 1.
  - `snapshot`: options `--exp-us --gain --laser --led --out` (default `/tmp/scanner`); writes `snapshot_cam{0,1}.png` 8-bit rotated 90° clockwise for viewing, prints mean, p99, clipped count, dt_us.
  - `session new <name>`, `session list`.
  - `calib-pair`, `stop-set --step K [--n N]`: on the current session.
  - `calibrate <session-dir>`: load all `*_calib_*` pairs → `calibrate_stereo` → `save_calib` (keeps plane from the old file? **no**: a new camera calibration invalidates the plane; write `laser_plane = null` and print that `fit-plane` must be rerun) + `calib_report.txt` and overlays in `<calib_dir>/<timestamp>/`; on `CalibError` write the report from the partial result and exit 4.
  - `fit-plane <session-dir>`: group laser_on/laser_off pairs by step and index → `find_peaks` (on, &off) per camera → `fit_laser_plane` → update `calib.json`; print report; no calib → exit 5 "run calibrate first".
  - `profile <session-dir> [--step K]`: per step, all on/off index pairs → peaks → `build_profile` (plane if present; else warning) → union of points → `write_profile(<session>/profiles, step, …)`; print a one-line summary per step. Missing `calib.json` → exit 5 with its path.
  - Hardware commands use `open_hardware`, wrap the controller, and `install_cleanup_on_signal([&]{ ctl.all_off(); })`.
- [ ] **Step 3: Offline tests** `test_cmd_offline.cpp` (the command functions are callable without `main`: `int run_profile(const Config&, const fs::path& session, std::optional<int> step)` etc., declared in `commands.hpp`): build a session on disk from the synthetic rig (Task 4 helper renders laser-on images by drawing a Gaussian line at each projected point; laser-off = background) plus a `calib.json` with the rig model and plane → `run_profile` writes `profiles/step000.ply` whose points are within 0.05 mm of the plane; `run_profile` without `calib.json` returns 5; `run_calibrate` on synthetic calib pairs (Task 5 renderer, saved as 16-bit PNG ×4) writes `calib.json` with `laser_plane == null`. `test_signals.cpp`: fork a child that installs cleanup writing a marker file, raise SIGTERM, parent checks the marker exists and the child died by SIGTERM.
- [ ] **Step 4: `tools/hw_check.sh`** (installed to `/usr/lib/scanner/hw_check.sh`), each step prints PASS/FAIL and the evidence:
  1. `rpicam-hello --list-cameras` lists two `imx296`.
  2. `cat /sys/module/imx296/parameters/trigger_mode` is 1.
  3. `scanner status` exit 0.
  4. `scanner snapshot` ×10: parse `dt_us`, max < 100.
  5. Exposure ratio: snapshot at `--exp-us 1000` and `2000`, mean ratio 1.8–2.2 (point the cameras at a static, lit scene).
  6. `scanner snapshot --laser` vs without: mean differs (prints both).
  7. Prints `dpkg -s libcamera0.8 | grep Version` and reminds to check the timeout-crash fix.
- [ ] **Step 5: Run** all tests → PASS; `docker/build.sh package` → deb contains `/usr/bin/scanner`, `/usr/lib/scanner/hw_check.sh`, `/etc/scanner/scanner.json`.
- [ ] **Step 6: Checkpoint.**

---

### Task 8: Image integration and documentation

**Files:**
- Modify: `firmware/README.md` (rewrite), `firmware/os/README.md` (deb section)
- Create: `firmware/pico/README.md` (moved content of the old `firmware/README.md`, marked "later")
- Create: `firmware/scanner/README.md`
- Modify: `README.md` (top level) layout table rows for `firmware/` and `app/` only
- Modify: `firmware/docs/superpowers/specs/2026-12-07-rpi5-firmware-design.md` §8 if anything got resolved

**Interfaces:**
- Consumes: Task 1 build, Task 7 `.deb`.

- [ ] **Step 1:** `firmware/scanner/docker/build.sh package`, then `cd firmware/os && ./build.sh` (with the deb; `CONTINUE` reuse is fine).
- [ ] **Step 2:** `tools/check_image.sh deploy/scanner3d-*.img.xz` → all PASS including `/usr/bin/scanner`.
- [ ] **Step 3:** `firmware/README.md`: what's here (os, scanner, pico-later, docs), the 3-command quick start (package deb, build image, flash), first boot checklist (`ssh scanner@scanner3d.local`, `sudo /usr/lib/scanner/hw_check.sh`), and the stage 1 workflow: `scanner session new calib01` → 25–40× `calib-pair` → `scanner calibrate` → `session new plane01` + `stop-set` at several board distances → `fit-plane` → `session new part01` + `stop-set --step K` per hand-turned stop → `profile` → `rsync -a scanner@scanner3d.local:/var/lib/scanner/sessions/ ./sessions/`.
- [ ] **Step 4:** `firmware/scanner/README.md`: module map, build/test commands, config keys table (from `config/scanner.json`), file formats (session layout, `pair.json`, `calib.json`, profile PLY/JSON).
- [ ] **Step 5:** top-level `README.md`: `firmware/` row → "Pi 5 SD image (pi-gen) and the `scanner` device program (C++): capture, calibration, laser profiles. SKR Pico firmware later in `firmware/pico/`" status "In progress"; `app/` row → "Processing on top of `scanner` output: fusion, meshing, UI" status "Planned".
- [ ] **Step 6: Checkpoint** — final report: test counts, image path and size, open items for the Pi bring-up (spec §8).
