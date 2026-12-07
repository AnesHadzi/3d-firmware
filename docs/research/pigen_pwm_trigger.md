# Research: pi-gen, Pi 5 PWM on GPIO18, IMX296 trigger (2026-12-07)

Collected by a research agent (repos cloned and read; InnoMaker binary disassembled). *Unconfirmed* = not verified.

## pi-gen
- Use branch `arm64` (tag `2026-12-06-raspios-trixie-arm64`, commit `ac7da68`). `RELEASE` defaults to `trixie`. https://github.com/RPi-Distro/pi-gen/tree/arm64
- Stage layout: `prerun.sh` with `[ ! -d "${ROOTFS_DIR}" ] && copy_previous`; substeps `NN-name/` with `00-packages` / `00-packages-nr` (no recommends), `00-debconf`, `00-patches/`, `00-run.sh` (host side, executable, writes `${ROOTFS_DIR}`, use `on_chroot << EOF` for chroot), `00-run-chroot.sh` (runs in chroot). `EXPORT_IMAGE` file makes the stage export an image (set `IMG_SUFFIX`). `SKIP`, `SKIP_IMAGES`. `STAGE_LIST="stage0 stage1 stage2 stage-scanner"` (quoted).
- Lite + custom stage: `EXPORT_IMAGE` in the custom stage, `SKIP_IMAGES` in stage2.
- Config: `FIRST_USER_NAME`; `FIRST_USER_PASS` (unset → account locked); `DISABLE_FIRST_BOOT_USER_RENAME=1` (needs `FIRST_USER_PASS`); `ENABLE_SSH=1`; `PUBKEY_SSH_FIRST_USER` (authorized_keys content); `PUBKEY_ONLY_SSH=1`; `TARGET_HOSTNAME`; `PASSWORDLESS_SUDO`; `ENABLE_CLOUD_INIT` (default 1; set 0).
- **Docker:** the Dockerfile does `COPY . /pi-gen/`, so **custom stages must be copied inside the pi-gen checkout**; only the config file is mounted. Base `debian:trixie`, `--privileged`. binfmt check `arch-test` passes natively on aarch64 (OrbStack) → no qemu (*inferred*). Loop devices created by `ensure_next_loopdev`. `CONTINUE=1` reuses `pigen_work`, `PRESERVE_CONTAINER=1` keeps it; an existing container without `CONTINUE` aborts the build. Rebuild last stage: `PRESERVE_CONTAINER=1 CONTINUE=1 CLEAN=1 ./build-docker.sh`.
- Known Apple Silicon issues: none specific to OrbStack found (*unconfirmed*); old M1 reports: issue #764.

## Pi 5 PWM on GPIO18
- `dtoverlay=pwm,pin=18,func=2` (defaults; resolves to RP1 PWM0). https://github.com/raspberrypi/linux/blob/rpi-6.12.y/arch/arm/boot/dts/overlays/README
- GPIO18 = RP1 PWM0 **channel 2** → `echo 2 > /sys/class/pwm/pwmchipN/export`, then `pwm2/`.
- **Chip number N varies** (pwmchip0 or pwmchip2; fan uses rp1_pwm1). Find at runtime: the chip whose `device` symlink resolves to a path ending in `1f00098000.pwm`.
- **Inversed polarity supported** by `pwm-rp1.c`.
- libgpiod on Trixie: **2.2.1** (v2 API).

## IMX296 trigger
- Kernel driver (`drivers/media/i2c/imx296.c`, rpi-6.12.y): `module_param(trigger_mode, int, 0644)`, global; read at **every stream start** in `imx296_stream_on()`, writes `0x300B` (TRIGEN) and `0x30AE` (LOWLAGTRG) to 1 when on, **to 0 otherwise**. Per-camera override: device-tree `trigger-mode` (overlay param `sync-sink`, added 2025-04-29).
- → **Use the module parameter** (e.g. `/etc/modprobe.d/imx296.conf: options imx296 trigger_mode=1`, or write the sysfs file before streaming). The InnoMaker I2C writes are overwritten at stream start under the stock driver.
- InnoMaker repo has no C source: `FAQ/imx296_trigger` (binary) writes at 0x1a with `I2C_SLAVE_FORCE`: on = `0x300A=1, 0x3000=1, 0x3000=0, 0x300B=1, 0x30AE=1, 0x300A=0`; off = same with `0x300B=0, 0x30AE=0`. `i2c.py` is their documented replacement. Buses: CAM1 i2c-4, CAM0 i2c-6.
- Official docs: exposure = low pulse + 14.26 µs; frame rate = PWM frequency; the official GS camera's XTR is a 1.8 V input (the InnoMaker board has its own opto input at 3.3–5 V, see `../../../docs/imx296_pi5_setup.md`).
- Raw on Pi 5: `R10_CSI2P` becomes compressed `MONO_PISP_COMP1`; request `R10`/`R16` → **R16**, LSB zero-padded (value << 6). rpicam: `--mode 1456:1088:10:U`.

## libcamera timeout
- `/usr/share/libcamera/pipeline/rpi/pisp/example.yaml` → copy, set `"camera_timeout_value_ms": 60000`, `LIBCAMERA_RPI_CONFIG_FILE`. RPi archive libcamera: 0.8.0+rpt20261104. Whether the Trixie package ships the file at that path: *unconfirmed* (check in the image build).
