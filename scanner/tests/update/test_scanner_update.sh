#!/bin/sh
# End-to-end test of tools/make_update.sh + tools/scanner-update with throwaway keys and dummy scanner packages.
# Usage: test_scanner_update.sh TOOLS_DIR. The install part runs only as root (the build container) with no real
# scanner package installed; it installs and removes a dummy "scanner" package.
set -u
TOOLS="$1"
T="$(mktemp -d)"; trap 'rm -rf "$T"' EXIT
FAIL=0
ok()   { echo "ok   $1"; }
bad()  { echo "FAIL $1"; FAIL=1; }
expect_ok()   { name="$1"; shift; if out="$("$@" 2>&1)"; then ok "$name"; else bad "$name: $out"; fi; }
expect_fail() { name="$1"; want="$2"; shift 2
  if out="$("$@" 2>&1)"; then bad "$name: accepted"; elif printf '%s' "$out" | grep -q "$want"; then ok "$name"
  else bad "$name: wrong error: $out"; fi; }

openssl genpkey -algorithm ed25519 -out "$T/k.pem" 2>/dev/null
openssl pkey -in "$T/k.pem" -pubout -out "$T/k.pub"
openssl genpkey -algorithm ed25519 -out "$T/other.pem" 2>/dev/null
export SCANNER_UPDATE_KEY="$T/k.pub" SCANNER_UPDATE_STATE="$T/state"

mkdeb() {   # version depends -> $T/scanner_<version>.deb
  d="$T/pkg-$1"; mkdir -p "$d/DEBIAN" "$d/usr/share/scanner-dummy"
  echo "$1" > "$d/usr/share/scanner-dummy/version"
  { echo "Package: scanner"; echo "Version: $1"; echo "Architecture: arm64"; echo "Maintainer: test <t@localhost>"
    [ -n "$2" ] && echo "Depends: $2"; echo "Description: dummy"; } > "$d/DEBIAN/control"
  dpkg-deb --root-owner-group --build "$d" "$T/scanner_$1.deb" >/dev/null
}
mkdeb 9.9.9 ""
mkdeb 9.9.10 "scanner-nonexistent-dependency-xyz"
"$TOOLS/make_update.sh" "$T/scanner_9.9.9.deb" "$T/k.pem" "$T/out" >/dev/null
"$TOOLS/make_update.sh" "$T/scanner_9.9.10.deb" "$T/k.pem" "$T/out" >/dev/null
GOOD="$T/out/scanner-9.9.9.update"

expect_ok   "valid update verifies" "$TOOLS/scanner-update" verify "$GOOD"
out="$("$TOOLS/scanner-update" verify "$GOOD" 2>&1)"
printf '%s' "$out" | grep -q '"version":"9.9.9"' && ok "verify prints the version" || bad "verify output: $out"

# tampered package
mkdir -p "$T/tamper" && tar -xf "$GOOD" -C "$T/tamper"
printf 'x' >> "$T/tamper/scanner.deb"
tar --format=ustar -cf "$T/tampered.update" -C "$T/tamper" manifest.txt manifest.sig scanner.deb
expect_fail "tampered package" "checksum" "$TOOLS/scanner-update" verify "$T/tampered.update"
# signed with another key
"$TOOLS/make_update.sh" "$T/scanner_9.9.9.deb" "$T/other.pem" "$T/out2" >/dev/null
expect_fail "foreign key" "signature check failed" "$TOOLS/scanner-update" verify "$T/out2/scanner-9.9.9.update"
# edited manifest (signature no longer matches)
mkdir -p "$T/man" && tar -xf "$GOOD" -C "$T/man" && sed -i 's/^version=.*/version=99.0/' "$T/man/manifest.txt"
tar --format=ustar -cf "$T/man.update" -C "$T/man" manifest.txt manifest.sig scanner.deb
expect_fail "edited manifest" "signature check failed" "$TOOLS/scanner-update" verify "$T/man.update"
# extra member / not a tar
cp "$GOOD" "$T/extra.update" && echo hi > "$T/evil.sh" && tar --append -f "$T/extra.update" -C "$T" evil.sh
expect_fail "extra member" "unexpected contents" "$TOOLS/scanner-update" verify "$T/extra.update"
# symlink member (would let the uploader swap content after the checks)
mkdir -p "$T/sym" && tar -xf "$GOOD" -C "$T/sym" && mv "$T/sym/scanner.deb" "$T/real.deb" && ln -s "$T/real.deb" "$T/sym/scanner.deb"
tar --format=ustar -cf "$T/sym.update" -C "$T/sym" manifest.txt manifest.sig scanner.deb
expect_fail "symlink member" "plain files" "$TOOLS/scanner-update" verify "$T/sym.update"
echo "garbage" > "$T/garbage.update"
expect_fail "not a tar" "not an update file" "$TOOLS/scanner-update" verify "$T/garbage.update"
# missing dependency
expect_fail "missing dependency" "does not have\|dependency check failed" "$TOOLS/scanner-update" verify "$T/out/scanner-9.9.10.update"

if [ "$(id -u)" = 0 ] && ! dpkg-query -W scanner >/dev/null 2>&1; then
  cp "$GOOD" "$T/up.update"
  expect_ok "install as root" "$TOOLS/scanner-update" install "$T/up.update"
  [ "$(dpkg-query -W -f '${Version}' scanner)" = 9.9.9 ] && ok "dummy 9.9.9 installed" || bad "not installed"
  grep -q '"ok":true' "$T/state/result.json" && ok "result.json ok" || bad "result.json: $(cat "$T/state/result.json")"
  grep -q "installing scanner 9.9.9" "$T/state/update.log" && ok "update.log written" || bad "update.log missing"
  [ ! -f "$T/up.update" ] && ok "upload removed" || bad "upload kept"
  expect_fail "same version refused" "not newer" "$TOOLS/scanner-update" verify "$GOOD"
  expect_ok   "same version with --allow-older" "$TOOLS/scanner-update" verify "$GOOD" --allow-older
  cp "$T/tampered.update" "$T/up2.update"
  expect_fail "install of tampered file" "checksum" "$TOOLS/scanner-update" install "$T/up2.update"
  grep -q '"ok":false.*checksum' "$T/state/result.json" && ok "failed result.json names the reason" || bad "result.json after failure: $(cat "$T/state/result.json")"
  [ "$(stat -c '%u %a' "$T/state")" = "0 755" ] && ok "state dir root 755" || bad "state dir: $(stat -c '%u %a' "$T/state")"
  [ "$(stat -c '%a' "$T/state/result.json")" = 644 ] && ok "result.json 644" || bad "result.json mode"
  ls -A "$T/state" | grep -q '^\.tmp' && bad "temp files left in state" || ok "no temp files left"
  ln -s /etc "$T/state-link"
  cp "$GOOD" "$T/up3.update"
  SCANNER_UPDATE_STATE="$T/state-link" "$TOOLS/scanner-update" install "$T/up3.update" >/dev/null 2>&1 && bad "symlinked state accepted" || ok "symlinked state refused"
  if command -v visudo >/dev/null 2>&1; then
    visudo -cqf "$TOOLS/../config/scanner-sudoers" && ok "sudoers drop-in valid" || bad "sudoers drop-in invalid"
  fi
  dpkg -r scanner >/dev/null 2>&1
else
  echo "skip install tests (not root, or a scanner package is installed)"
fi
exit $FAIL
