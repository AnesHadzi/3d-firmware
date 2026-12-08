#!/bin/bash -e
if ls files/*.deb >/dev/null 2>&1; then
	install -m 644 files/*.deb "${ROOTFS_DIR}/tmp/"
	on_chroot << EOF
apt-get install -y /tmp/scanner_*.deb && rm /tmp/scanner_*.deb
EOF
fi
install -d "${ROOTFS_DIR}/var/lib/scanner/sessions" "${ROOTFS_DIR}/var/lib/scanner/calib"
on_chroot << EOF
chown -R "${FIRST_USER_NAME}:${FIRST_USER_NAME}" /var/lib/scanner
EOF
echo "scanner3d-$(date -d "${IMG_DATE:-now}" +%F 2>/dev/null || date +%F)" > "${ROOTFS_DIR}/etc/scanner3d-release"
