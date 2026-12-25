# firmware

Everything that runs on the scanner's Raspberry Pi 5.

## What is here
| Folder | What | Status |
|---|---|---|
| `os/` | Pi 5 SD image (pi-gen in Docker): IMX296 cameras, PWM trigger, the `scanner` .deb preinstalled. See `os/README.md` | Built, not yet booted on hardware |
| `scanner/` | The `scanner` device program (C++20): capture, stereo calibration, laser plane, profiles. See `scanner/README.md` | Tests pass, hardware code not yet run on a Pi |
| `pico/` | SKR Pico wiring and setup (the firmware is in `scanner/pico/`) | Motors run; trigger later |
| `docs/` | Design spec: `docs/superpowers/specs/2026-12-07-rpi5-firmware-design.md` (open items in section 8) | Current |

## Quick start
Build the image, then log in with the password from `os/deploy/credentials.txt` or with your SSH key.

    cd firmware/scanner && docker/build.sh package        # scanner_*_arm64.deb into dist/
    cd ../os && SSH_PUBKEY_FILE=none REBUILD=1 ./build.sh # password login, like Raspberry Pi Imager
    cd ../os && REBUILD=1 ./build.sh                      # or key-only login with ~/.ssh/id_ed25519.pub (or SSH_PUBKEY_FILE=...)
    EXPECT_DEB=yes tools/check_image.sh deploy/scanner3d-*.img.xz   # requires /usr/bin/scanner, udev rule, tmpfiles, web UI files, enabled scanner-web.service

Flash `os/deploy/scanner3d-<date>.img.xz` with Raspberry Pi Imager ("Use custom") or `xzcat ... | sudo dd of=/dev/rdiskN bs=4m`. `REBUILD=1` is needed whenever the .deb changed. Details: `os/README.md`.

## Web UI
Once the Pi is up, open `http://scanner3d.local/` (service `scanner-web`, `systemctl status scanner-web`). The image records its build date in `/etc/scanner3d-release`. To work on the UI on a Mac: `python3 scanner/web/dev/mock_api.py --three-root <three dir>` (details in `scanner/README.md`).

## First boot checklist
1. `ssh scanner@scanner3d.local` (password from `os/deploy/credentials.txt`, or your key if the image was built key-only). Use Ethernet for the first boot: Wi-Fi is not configured in the image.
2. `/usr/lib/scanner/hw_check.sh` as user `scanner`, **without sudo** (it refuses root, so that permission problems show up; output goes to a new `mktemp -d` directory it prints). Step 5 needs a bright, static scene: it compares raw means and the sensor black level (about 60 of 1023) is not subtracted.
3. First hardware checks (none of this has run on a Pi yet: `LibcameraCamera`, the gpiod pins and the PWM are untested):
   - R16 at 1456x1088 is accepted by both cameras.
   - The PWM chip is found (device suffix `1f00098000.pwm`).
   - GPIO 23 and 24 toggle.
   - Both cameras match `i2c@88000` (cam0) and `i2c@80000` (cam1).
   - The installed libcamera has the May 2026 fix for the crash with a nonzero `camera_timeout_value_ms`.
4. `scanner status` exits 0 (as user `scanner`, no sudo). A missing `calib.json` is only a WARN.

If the laser (or LED) is on after a crash, run `scanner off`.

## Stage 1 workflow
All commands run on the Pi. The current session is stored in `/var/lib/scanner/current_session`.

1. `scanner session new calib01`, then 25 to 40 times `scanner calib-pair`, moving the board between shots.
2. `scanner calibrate <session dir>` writes `/var/lib/scanner/calib/calib.json` (the laser plane is empty, `null`). The report and overlays go to a timestamped subfolder. Fix the board or the pose set if it exits with 4.
3. `scanner session new plane01`, then `scanner stop-set --step K` with the board at several distances. Then `scanner fit-plane <session dir>`, which adds the plane to `calib.json`.
4. `scanner session new part01`, then `scanner stop-set --step K` for each hand-turned stop. Then `scanner profile <session dir>`, which writes `<session>/profiles/stepKKK.{ply,json}`.
5. On the laptop: `rsync -a scanner@scanner3d.local:/var/lib/scanner/sessions/ ./sessions/`

Exit codes: 0 ok, 1 hardware, capture or I/O error (also a FAIL in `status`, or `off` could not switch everything off), 2 usage, 3 config, 4 calibrate or fit-plane failed, 5 `calib.json` missing. Details: `scanner/README.md`.
