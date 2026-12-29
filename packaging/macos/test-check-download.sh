#!/bin/bash
# Tests check-download.sh with made-up files and a key that is thrown away. Works on macOS and Linux, needs no network.
set -euo pipefail
cd "$(dirname "$0")/../.."
OPENSSL=openssl
openssl version | grep -q '^OpenSSL' || OPENSSL=/opt/homebrew/opt/openssl@3/bin/openssl
T=$(mktemp -d); trap 'rm -rf "$T"' EXIT
mkdir -p "$T/app/packaging/macos" "$T/web"
cp packaging/macos/check-download.sh packaging/macos/release.env "$T/app/packaging/macos/"
FILE=Sound2Light.dmg   # LATEST_DMG in release.env

new_key() { "$OPENSSL" genpkey -algorithm ed25519 -out "$T/$1.pem"; }
# <version in the signed text> <key>
publish() {
	echo "made-up DMG" > "$T/web/$FILE"
	printf '%s  Sound2Light_%s_macOS_arm64.dmg\n' "$(shasum -a 256 "$T/web/$FILE" | cut -c1-64)" "$1" > "$T/web/$FILE.sha256"
	"$OPENSSL" pkeyutl -sign -rawin -inkey "$T/$2.pem" -in "$T/web/$FILE.sha256" -out "$T/sig"
	base64 < "$T/sig" > "$T/web/$FILE.sha256.sig"
}
# <yes or no> <expected text> <what is tested>
expect() {
	local result=yes output
	rm -rf "$T/out"
	output=$(PUBLIC_URL="file://$T/web" "$T/app/packaging/macos/check-download.sh" 1.2.3 "$T/out" 2>&1) || result=no
	if [ "$result" != "$1" ] || ! grep -qF "$2" <<< "$output"; then echo "FAILED: $3: $output" >&2; exit 1; fi
	if [ "$1" = no ] && [ -e "$T/out/Sound2Light_1.2.3_macOS_arm64.dmg" ]; then echo "FAILED: $3: the DMG was kept" >&2; exit 1; fi
	echo "ok: $3"
}

new_key ours; new_key other
"$OPENSSL" pkey -in "$T/ours.pem" -pubout -outform DER | tail -c 32 | base64 > "$T/app/packaging/macos/sparkle.pub"

publish 1.2.3 ours;                                   expect yes "is the one that was published" "the right DMG"
echo "more" >> "$T/web/$FILE";                        expect no "doesn't match its signed checksum" "an exchanged DMG"
publish 1.2.3 ours; sed -i.bak 's/^./x/' "$T/web/$FILE.sha256"; expect no "isn't signed with the update key" "a changed checksum"
publish 1.2.3 other;                                  expect no "isn't signed with the update key" "another key"
publish 1.2.2 ours;                                   expect no "isn't version 1.2.3" "an older release"
publish 1.2.3 ours; rm "$T/web/$FILE.sha256.sig";     expect no "Can't be downloaded" "a missing signature"
