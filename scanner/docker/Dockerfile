FROM --platform=linux/arm64 debian:trixie
# Raspberry Pi archive configured as pi-gen does (stage0/00-configure-apt): deb822 .sources + Signed-By keyring.
# The keyring file is copied from pi-gen (Trixie-compatible, passes sqv policy) so this build is self-contained.
COPY raspberrypi-archive-keyring.pgp /usr/share/keyrings/raspberrypi-archive-keyring.pgp
RUN printf 'Types: deb\nURIs: http://archive.raspberrypi.com/debian/\nSuites: trixie\nComponents: main\nSigned-By: /usr/share/keyrings/raspberrypi-archive-keyring.pgp\n' \
    > /etc/apt/sources.list.d/raspi.sources \
 && apt-get update && apt-get install -y --no-install-recommends \
    ca-certificates build-essential cmake ninja-build pkg-config file dpkg-dev \
    libcamera-dev libopencv-dev libgpiod-dev nlohmann-json3-dev libcli11-dev libgtest-dev libgmock-dev libcpp-httplib-dev \
    libocct-data-exchange-dev libocct-modeling-algorithms-dev python3-numpy python3-scipy \
 && rm -rf /var/lib/apt/lists/*
WORKDIR /src
