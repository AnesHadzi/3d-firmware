#!/usr/bin/env bash
# Usage: docker/build.sh {image|build|test|package|keygen|update} [extra args -> ctest for 'test']
#   keygen: create the update signing key in $KEY_DIR (default .keys/, gitignored) and write the public
#           key to config/update-key.pem (installed on the scanner; commit it)
#   update: package, then sign dist/scanner_*_arm64.deb into dist/scanner-<version>.update
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
TAG=scanner-build:trixie-cad   # another name whenever the Dockerfile changes: the old image is then not used by mistake
BUILD_DIR="${BUILD_DIR:-build}"
cmd="${1:-build}"; shift || true

build_image() { docker build --platform linux/arm64 -t "$TAG" "$HERE"; }
if [ "$cmd" = image ]; then build_image; exit 0; fi
docker image inspect "$TAG" >/dev/null 2>&1 || build_image

run() {
  docker run --rm --platform linux/arm64 -v "$ROOT:/src" -w /src -e BUILD_DIR="$BUILD_DIR" "$TAG" bash -euo pipefail -c "$1" bash "${@:2}"
}
CFG='cmake -S . -B "$BUILD_DIR" -G Ninja -DCMAKE_BUILD_TYPE=RelWithDebInfo && cmake --build "$BUILD_DIR"'
case "$cmd" in
  build) run "$CFG" ;;
  test)  run "$CFG && ctest --test-dir \"\$BUILD_DIR\" --output-on-failure \"\$@\"" "$@" ;;
  package) run "$CFG && mkdir -p dist && (cd \"\$BUILD_DIR\" && cpack -G DEB -B /src/dist)" ;;
  keygen|update)
    KEY_DIR="${KEY_DIR:-$ROOT/.keys}"
    mkdir -p "$KEY_DIR"; chmod 700 "$KEY_DIR"
    keyrun() { docker run --rm --platform linux/arm64 -v "$ROOT:/src" -v "$KEY_DIR:/keys" -w /src "$TAG" bash -euo pipefail -c "$1"; }
    if [ "$cmd" = keygen ]; then
      [ -f "$KEY_DIR/update-signing.pem" ] && { echo "key exists: $KEY_DIR/update-signing.pem" >&2; exit 1; }
      keyrun "umask 077 && openssl genpkey -algorithm ed25519 -out /keys/update-signing.pem && openssl pkey -in /keys/update-signing.pem -pubout -out config/update-key.pem"
      echo "private key: $KEY_DIR/update-signing.pem (back it up; updates need it)"; echo "public key: config/update-key.pem"
    else
      "$0" package
      keyrun 'deb=$(ls -t dist/scanner_*_arm64.deb | head -1) && tools/make_update.sh "$deb" /keys/update-signing.pem dist'
    fi ;;
  *) echo "usage: $0 {image|build|test|package|keygen|update}" >&2; exit 1 ;;
esac
