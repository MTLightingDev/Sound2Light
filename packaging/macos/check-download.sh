#!/bin/bash
# Gets the published DMG and checks that it is exactly the one that release.sh published. Also works on Linux.
#
#   packaging/macos/check-download.sh <version> <folder>
#
# release.sh checks Apple's signature and notarization, then signs the checksum of the DMG with the update key. This
# checks the signature with sparkle.pub, so nobody can exchange the file in the bucket without that key.
set -euo pipefail
cd "$(dirname "$0")/../.."
. packaging/macos/release.env
VERSION=$1; FOLDER=$2
DMG="Sound2Light_${VERSION}_macOS_arm64.dmg"
KEY=$(head -1 packaging/macos/sparkle.pub)
mkdir -p "$FOLDER"; cd "$FOLDER"
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT

# The openssl of macOS is LibreSSL, which can't check this kind of signature
OPENSSL=
for o in openssl /opt/homebrew/opt/openssl@3/bin/openssl; do
	if "$o" version 2>/dev/null | grep -q '^OpenSSL [3-9]'; then OPENSSL=$o; break; fi
done
[ -n "$OPENSSL" ] || { echo "OpenSSL 3 or later is needed. On a Mac: brew install openssl@3" >&2; exit 1; }

get() { curl -fsS --retry 5 -o "$2" "$PUBLIC_URL/$1" || { echo "Can't be downloaded: $PUBLIC_URL/$1" >&2; exit 1; }; }
get "$LATEST_DMG.sha256" "$T/sum"
get "$LATEST_DMG.sha256.sig" "$T/sig.txt"

# sparkle.pub has only the 32 bytes of the Ed25519 key. OpenSSL needs the usual header before them:
printf -- '-----BEGIN PUBLIC KEY-----\nMCowBQYDK2VwAyEA%s\n-----END PUBLIC KEY-----\n' "$KEY" > "$T/key.pem"
base64 -d < "$T/sig.txt" > "$T/sig"
"$OPENSSL" pkeyutl -verify -pubin -inkey "$T/key.pem" -rawin -in "$T/sum" -sigfile "$T/sig" >/dev/null 2>&1 || {
	echo "The checksum isn't signed with the update key" >&2; exit 1; }

# The file name in the signed text has the version, so an older release isn't accepted either
[ "$(cat "$T/sum")" = "$(cut -c1-64 "$T/sum")  $DMG" ] || { echo "The published DMG isn't version $VERSION: $(cat "$T/sum")" >&2; exit 1; }
get "$LATEST_DMG" "$DMG"
shasum -a 256 -c "$T/sum" >/dev/null 2>&1 || { rm -f "$DMG"; echo "The DMG doesn't match its signed checksum" >&2; exit 1; }
echo "$DMG is the one that was published from the Mac"
