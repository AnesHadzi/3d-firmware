#!/bin/bash
# Build the scanner3d SD image with pi-gen (Docker). See README.md.
set -euo pipefail
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORK="$HERE/.work"
PIGEN="$WORK/pi-gen"
TAG="2026-12-06-raspios-trixie-arm64"
mkdir -p "$WORK" "$HERE/deploy"

# 1. pi-gen checkout
if [ -d "$PIGEN/.git" ] && [ "$(git -C "$PIGEN" describe --tags --exact-match 2>/dev/null || true)" = "$TAG" ]; then
  echo "pi-gen already at $TAG"
else
  rm -rf "$PIGEN"
  git clone --depth 1 --branch "$TAG" https://github.com/RPi-Distro/pi-gen.git "$PIGEN"
fi

# 2. custom stage
rm -rf "$PIGEN/stage-scanner"
cp -R "$HERE/stage-scanner" "$PIGEN/stage-scanner"
touch "$PIGEN/stage2/SKIP_IMAGES"
rm -f "$PIGEN"/stage-scanner/03-scanner/files/*.deb

# 3. scanner deb
DEB="${SCANNER_DEB:-}"
if [ -z "$DEB" ]; then
  DEB="$(ls -t "$HERE"/../scanner/dist/scanner_*_arm64.deb 2>/dev/null | head -n1 || true)"
fi
if [ -z "$DEB" ]; then
  echo "ERROR: no scanner .deb found. Build it first (firmware/scanner/docker/build.sh package) or run with SCANNER_DEB=skip." >&2
  exit 1
fi
if [ "$DEB" != "skip" ]; then
  [ -f "$DEB" ] || { echo "ERROR: SCANNER_DEB=$DEB not found" >&2; exit 1; }
  cp "$DEB" "$PIGEN/stage-scanner/03-scanner/files/"
fi

# 4. SSH key
KEYFILE=""
for f in "${SSH_PUBKEY_FILE:-}" "$HOME/.ssh/id_ed25519.pub" "$HOME/.ssh/id_rsa.pub"; do
  if [ -n "$f" ] && [ -f "$f" ]; then KEYFILE="$f"; break; fi
done
[ -n "$KEYFILE" ] || { echo "ERROR: no SSH public key. Set SSH_PUBKEY_FILE or create ~/.ssh/id_ed25519.pub" >&2; exit 1; }
PUBKEY="$(head -n1 "$KEYFILE")"

# 5. credentials + config
# A reused pigen_work container keeps the rootfs (user, password, authorized_keys) from the
# earlier build, so CONTINUE is only allowed when the key is unchanged; then the previous
# password is reused as well. Otherwise the container is removed and everything is rebuilt.
STATE="$WORK/last_build_inputs"
PASSFILE="$WORK/last_password"
KEYHASH="$(printf '%s' "$PUBKEY" | shasum -a 256 | cut -d' ' -f1)"
USE_CONTINUE=""
if [ -z "${REBUILD:-}" ] && docker container inspect pigen_work >/dev/null 2>&1 \
   && [ -f "$STATE" ] && [ "$(cat "$STATE")" = "$KEYHASH" ] && [ -s "$PASSFILE" ]; then
  USE_CONTINUE=1
  PASS="$(cat "$PASSFILE")"
else
  docker rm -v pigen_work >/dev/null 2>&1 || true
  rm -f "$STATE" "$PASSFILE"
  PASS="$(openssl rand -base64 18)"
fi
tpl="$(cat "$HERE/config.template")"
tpl="${tpl//@FIRST_USER_PASS@/$PASS}"
tpl="${tpl//@PUBKEY@/$PUBKEY}"
printf '%s\n' "$tpl" > "$PIGEN/config"

# 6. build
cd "$PIGEN"
[ -n "$USE_CONTINUE" ] && export CONTINUE=1
rm -rf "$PIGEN/deploy"
./build-docker.sh

# 7. collect
IMG="$(ls -t "$PIGEN"/deploy/*.img.xz | head -n1)"
OUT="$HERE/deploy/scanner3d-$(date +%F).img.xz"
cp "$IMG" "$OUT"
echo "Image: $OUT"

# 8. only after success: record inputs and write credentials
(umask 077
 printf '%s' "$PASS" > "$PASSFILE"
 printf '%s' "$KEYHASH" > "$STATE"
 printf 'user scanner / password %s — console only, SSH is key-only\n' "$PASS" > "$HERE/deploy/credentials.txt.tmp")
chmod 600 "$HERE/deploy/credentials.txt.tmp"
mv "$HERE/deploy/credentials.txt.tmp" "$HERE/deploy/credentials.txt"
