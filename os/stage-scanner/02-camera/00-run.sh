#!/bin/bash -e
install -d "${ROOTFS_DIR}/etc/scanner"
install -m 644 files/libcamera-timeout.yaml "${ROOTFS_DIR}/etc/scanner/libcamera-timeout.yaml"
install -m 644 files/imx296.conf "${ROOTFS_DIR}/etc/modprobe.d/imx296.conf"
on_chroot << EOF
for g in video i2c gpio; do getent group \$g >/dev/null || groupadd -r \$g; done
usermod -aG video,i2c,gpio "${FIRST_USER_NAME}"
EOF
