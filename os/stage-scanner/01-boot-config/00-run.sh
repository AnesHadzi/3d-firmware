#!/bin/bash -e
CFG="${ROOTFS_DIR}/boot/firmware/config.txt"
if ! grep -q '^# scanner3d$' "${CFG}"; then
	cat >> "${CFG}" <<'EOT'

# scanner3d
camera_auto_detect=0
dtoverlay=imx296,always-on,cam0
dtoverlay=imx296,always-on,cam1
dtparam=i2c_arm=on
dtoverlay=pwm,pin=18,func=2
gpio=23,24=op,dl
# serial console on header pins 8 (TX) / 10 (RX), 115200 8N1, 3.3 V
enable_uart=1
dtparam=uart0_console
EOT
fi
