#!/usr/bin/env bash
# Usage: docker/build.sh {image|build|test|package} [extra args -> ctest for 'test']
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"
ROOT="$(cd "$HERE/.." && pwd)"
TAG=scanner-build:trixie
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
  *) echo "usage: $0 {image|build|test|package}" >&2; exit 1 ;;
esac
