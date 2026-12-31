# firmware

Everything that runs on the scanner's Raspberry Pi 5.

## What is here
| Folder | What | Status |
|---|---|---|
| `os/` | Pi 5 SD image (pi-gen in Docker): IMX296 cameras, PWM trigger, the `scanner` .deb preinstalled. See `os/README.md` | In use |
| `scanner/` | The `scanner` device program (C++20): calibration, scan, mesh and the web UI. See `scanner/README.md` | In use |
| `pico/` | SKR Pico wiring and setup (the firmware is in `scanner/pico/`) | Turntable in use; the tilt arm needs mechanical tuning |
| `docs/plans/` | What is planned and done next: `mesh-precision.md`, `reliable-dots.md` | |
| `docs/research/` | Notes behind the design: cameras, trigger, triangulation, dots, camera drift | |

## Quick start
Build the image, then log in with the password from `os/deploy/credentials.txt` or with your SSH key.

    cd firmware/scanner && docker/build.sh package        # scanner_*_arm64.deb into dist/
    cd ../os && SSH_PUBKEY_FILE=none REBUILD=1 ./build.sh # password login, like Raspberry Pi Imager
    cd ../os && REBUILD=1 ./build.sh                      # or key-only login with ~/.ssh/id_ed25519.pub (or SSH_PUBKEY_FILE=...)
    EXPECT_DEB=yes tools/check_image.sh deploy/scanner3d-*.img.xz   # requires /usr/bin/scanner, udev rule, tmpfiles, web UI files, enabled scanner-web.service

Flash `os/deploy/scanner3d-<date>.img.xz` with Raspberry Pi Imager ("Use custom") or `xzcat ... | sudo dd of=/dev/rdiskN bs=4m`. `REBUILD=1` is needed whenever the .deb changed. Details: `os/README.md`.

## Web UI
Once the Pi is up, open `http://scanner3d.local/` (service `scanner-web`, `systemctl status scanner-web`). The image records its build date in `/etc/scanner3d-release`.

## First boot checklist
1. `ssh scanner@scanner3d.local` (password from `os/deploy/credentials.txt`, or your key if the image was built key-only). Use Ethernet for the first boot: Wi-Fi is not configured in the image.
2. `/usr/lib/scanner/hw_check.sh` as user `scanner`, **without sudo** (it refuses root, so that permission problems show up; output goes to a new `mktemp -d` directory it prints). Step 5 needs a bright, static scene: it compares raw means and the sensor black level (about 60 of 1023) is not subtracted.
3. `scanner status` exits 0 (as user `scanner`, no sudo). A missing `calib.json` is only a WARN.

If the laser (or LED) is on after a crash, run `scanner off`.

## How to scan
1. Web page, **Calibration**, step 1: 25 to 40 pictures of the ChArUco board (near, far, tilted), then **Calibrate**.
2. Step 2: empty disc, **Calibrate turntable**. Do it again after every camera calibration and when the cameras or the turntable were moved.
3. **Scan** page: put the object on the disc, press **Scan**. The mesh appears when the scan ends.
4. **Save scan** keeps the points on your computer (the scanner forgets them at the next scan), **Download STL** the mesh.

## Update
`cd scanner && docker/build.sh update` makes `dist/scanner-<version>.update`; install it on the web page, Settings, Updates.
