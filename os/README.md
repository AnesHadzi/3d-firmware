# scanner3d SD image

Builds a Raspberry Pi OS Lite (Trixie, arm64) image for the Pi 5 with pi-gen in Docker, plus a custom `stage-scanner` (IMX296 cameras, PWM trigger, libs for the `scanner` program).

## Prerequisites
- Docker (OrbStack or Docker Desktop), git, openssl. An SSH public key is optional.
- Roughly 20 GB free disk and 30-90 minutes.

## Build
    cd firmware/os
    SCANNER_DEB=skip ./build.sh        # without the scanner program
    ./build.sh                         # uses newest ../scanner/dist/scanner_*_arm64.deb

With the `scanner` program:

    cd firmware/scanner && docker/build.sh package    # dist/scanner_*_arm64.deb
    cd ../os && REBUILD=1 ./build.sh

A changed `.deb` is not picked up by a CONTINUE re-run, so use `REBUILD=1` after every new package. `tools/check_image.sh` then reports `/usr/bin/scanner` as PASS.

Environment variables:
- `SCANNER_DEB` - path to a `.deb`, or `skip`.
- `SSH_PUBKEY_FILE` - public key for user `scanner` (default `~/.ssh/id_ed25519.pub`, then `id_rsa.pub`). With a key, SSH is key-only. `none`, or no key found, gives password login.
- `SSH_PASSWORD=1` - allow password login even when a key is installed.
- `SCANNER_PASSWORD` - your own password instead of a random one.
- `REBUILD=1` - remove the `pigen_work` container and build from scratch. Without it, an existing container is re-used (`CONTINUE=1`) only if the SSH key, login mode and `SCANNER_PASSWORD` are unchanged since the last successful build (then the same password is kept); any change forces a full rebuild automatically. `credentials.txt` is written only after a successful build.

Output: `deploy/scanner3d-<date>.img.xz` and `deploy/credentials.txt` (the password is random per full build; a CONTINUE re-run reuses the previous one).

Verify: `tools/check_image.sh deploy/scanner3d-*.img.xz` (set `SSH_LOGIN=password` for a password-login image; set `EXPECT_DEB=yes` to require `/usr/bin/scanner`, the udev pwm rule and the tmpfiles entry). It also checks the `config.txt` lines, including `gpio=23,24=op,dl` (laser and LED driven low from boot).

## Flash
- Raspberry Pi Imager: "Use custom" and pick the `.img.xz` (set Wi-Fi in the Imager settings if needed), or
- `xzcat deploy/scanner3d-*.img.xz | sudo dd of=/dev/rdiskN bs=4m`

## First boot
    ssh scanner@scanner3d.local
Use the password from `deploy/credentials.txt`. A key-only image (built with a key, without `SSH_PASSWORD=1`) accepts only that key over SSH; the password then works on the console only. No setup wizard runs. Connect Ethernet: Wi-Fi is not configured in the image, and Imager's customization settings are not applied (cloud-init is off).

## Rebuild tips
- Changed `.deb` or `stage-scanner` files: use `REBUILD=1 ./build.sh` (a CONTINUE re-run does not redo finished stages).
- Stale or broken state: `REBUILD=1 ./build.sh`.
