#!/bin/sh
# Signs a scanner .deb into an update file for Settings -> Updates.
#   tools/make_update.sh DEB PRIVATE_KEY OUT_DIR   ->  OUT_DIR/scanner-<version>.update
# Needs OpenSSL 3 (Ed25519) and dpkg-deb: run it through `docker/build.sh update`.
set -eu
deb="$1"; key="$2"; out="$3"
[ -f "$deb" ] || { echo "no package: $deb" >&2; exit 1; }
[ -f "$key" ] || { echo "no signing key: $key (create one with: docker/build.sh keygen)" >&2; exit 1; }
ver="$(dpkg-deb -f "$deb" Version)"
[ "$(dpkg-deb -f "$deb" Package)" = scanner ] || { echo "not the scanner package" >&2; exit 1; }
tmp="$(mktemp -d)"; trap 'rm -rf "$tmp"' EXIT
cp "$deb" "$tmp/scanner.deb"
cat > "$tmp/manifest.txt" <<M
format=1
package=scanner
version=$ver
arch=$(dpkg-deb -f "$deb" Architecture)
sha256=$(sha256sum "$tmp/scanner.deb" | cut -d' ' -f1)
built_at=$(date -u +%Y-%m-%dT%H:%M:%SZ)
M
openssl pkeyutl -sign -inkey "$key" -rawin -in "$tmp/manifest.txt" -out "$tmp/manifest.sig"
mkdir -p "$out"
tar --format=ustar --owner=0 --group=0 --numeric-owner -cf "$out/scanner-$ver.update" -C "$tmp" manifest.txt manifest.sig scanner.deb
echo "$out/scanner-$ver.update"
