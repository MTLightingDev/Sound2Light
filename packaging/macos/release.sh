#!/bin/bash
# Creates a macOS release: a DMG for the GitHub release, and an update for installed copies (Sparkle).
#
#   packaging/macos/release.sh build     tests, builds, signs and notarizes. Nothing is published.
#   packaging/macos/release.sh publish   uploads exactly the files made by "build"
#
# The version is VERSION_STRING in src/versionInfo.h, the release notes are doc/releases/<version>.md.
# The results are in release/. See "Making a release" in doc/building.md for the setup.
set -euo pipefail
cd "$(dirname "$0")/../.."
. packaging/macos/release.env

VERSION=$(sed -n 's/.*VERSION_STRING = "\([0-9.]*\)".*/\1/p' src/versionInfo.h)
[[ "$VERSION" =~ ^[0-9]+\.[0-9]+\.[0-9]+$ ]] || { echo "VERSION_STRING has to look like 1.0.1" >&2; exit 1; }
NOTES="doc/releases/$VERSION.md"
[ -f "$NOTES" ] || { echo "Write the release notes first: $NOTES" >&2; exit 1; }
SPARKLE=third_party/Sparkle/bin
OUT="release/$VERSION"
DMG="$OUT/Sound2Light_${VERSION}_macOS_arm64.dmg"
SYMBOLS="$OUT/Sound2Light_${VERSION}_macOS_arm64_symbols.zip"   # to read crash reports, see doc/building.md
UPDATES=release/updates   # a mirror of releases/ in the bucket
step() { echo; echo "== $*"; }

build() {
	step "Checking keys"
	[ "$("$SPARKLE/generate_keys" --account "$KEY_ACCOUNT" -p)" = "$(head -1 packaging/macos/sparkle.pub)" ] || {
		echo "The update key in the login keychain (account $KEY_ACCOUNT) isn't the one in sparkle.pub." >&2; exit 1; }
	ID=$(security find-identity -v -p codesigning | sed -n 's/.*"\(Developer ID Application: .*\)"/\1/p' | head -1)
	[ -n "$ID" ] || { echo "No Developer ID Application certificate" >&2; exit 1; }
	xcrun notarytool history --keychain-profile "$NOTARY_PROFILE" >/dev/null || { echo "No access to notarization" >&2; exit 1; }

	step "Building and testing $VERSION"
	cmake -S . -B build-release -DCMAKE_BUILD_TYPE=Release -DENABLE_UPDATES=ON "-DUPDATE_URL=$PUBLIC_URL" \
		"-DCODESIGN_IDENTITY=$ID" "-DNOTARY_PROFILE=$NOTARY_PROFILE" >/dev/null
	cmake --build build-release --parallel 8 | tail -1
	ctest --test-dir build-release --parallel 5 --output-on-failure

	step "Packaging, signing and notarizing"
	cmake --build build-release --target package_app
	rm -rf "$OUT" && mkdir -p "$OUT"
	cp "build-release/package/$(basename "$DMG")" "$DMG"
	APP=build-release/package/dmg/Sound2Light.app
	BUILD=$(plutil -extract CFBundleVersion raw "$APP/Contents/Info.plist")

	step "Keeping the debug symbols"
	DSYM="$OUT/Sound2Light.dSYM"
	dsymutil build-release/Sound2Light.app/Contents/MacOS/Sound2Light -o "$DSYM"
	uuid() { dwarfdump --uuid "$1" | awk '{ print $2 }'; }
	[ -n "$(uuid "$DSYM")" ] && [ "$(uuid "$DSYM")" = "$(uuid "$APP/Contents/MacOS/Sound2Light")" ] || {
		echo "The debug symbols don't belong to the packaged app" >&2; exit 1; }
	ditto -c -k --keepParent "$DSYM" "$SYMBOLS"
	rm -rf "$DSYM"

	ditto -c -k --sequesterRsrc --keepParent "$APP" "$OUT/Sound2Light-$VERSION-$BUILD.zip"

	# text for the GitHub release
	{
		cat "$NOTES"
		printf '\n## Download\n\n'
		printf -- '- **Mac** (Apple Silicon, macOS 26 or later): `%s` below. Open it and drag Sound2Light to Applications. The app is signed and notarized, and tells you about new versions.\n' "$(basename "$DMG")"
		printf -- '- **Windows:** from the Microsoft Store, which signs the app and keeps it up to date. See the [README](%s#install) for the link. There is no Windows download here.\n' "$REPOSITORY"
		printf '\nSHA-256 of the Mac download: `%s`\n' "$(shasum -a 256 "$DMG" | cut -d' ' -f1)"
	} > "$OUT/github-release.md"
	echo; echo "Ready in $OUT, nothing is published yet:"; ls "$OUT"
}

publish() {
	ZIP=$(ls "$OUT"/Sound2Light-"$VERSION"-*.zip)
	NAME=$(basename "$ZIP" .zip); BUILD=${NAME##*-}
	aws_s3 s3 ls "s3://$BUCKET/" >/dev/null || { echo "Can't reach the bucket, see doc/building.md" >&2; exit 1; }

	step "Fetching the published releases"
	mkdir -p "$UPDATES"
	aws_s3 s3 sync "s3://$BUCKET/releases/" "$UPDATES/" --delete --exclude appcast.xml --exclude "old_updates/*" --no-progress
	rm -f "$UPDATES/appcast.xml"
	if aws_s3 s3 ls "s3://$BUCKET/" | awk '$NF == "appcast.xml" { found = 1 } END { exit !found }'; then
		aws_s3 s3 cp "s3://$BUCKET/appcast.xml" "$UPDATES/appcast.xml" --no-progress
	fi

	step "Adding the update to appcast.xml"
	cp "$ZIP" "$UPDATES/"; cp "$NOTES" "$UPDATES/$NAME.md"
	# generate_keys made the key, so macOS lets it read it without asking. The copy is deleted right after.
	K=$(mktemp -d); trap 'rm -rf "$K"' EXIT
	"$SPARKLE/generate_keys" --account "$KEY_ACCOUNT" -x "$K/key" >/dev/null
	"$SPARKLE/generate_appcast" --ed-key-file "$K/key" --download-url-prefix "$PUBLIC_URL/releases/" \
		--embed-release-notes --maximum-deltas 3 -o "$UPDATES/appcast.xml" "$UPDATES"
	rm -rf "$K"
	grep -q "<sparkle:version>$BUILD<" "$UPDATES/appcast.xml" && grep -q "$NAME.zip.*edSignature" "$UPDATES/appcast.xml" || {
		echo "The new version isn't in appcast.xml, or not signed" >&2; exit 1; }

	step "Uploading"
	# appcast.xml last, so that no Mac sees an update before it exists
	aws_s3 s3 sync "$UPDATES/" "s3://$BUCKET/releases/" --exclude appcast.xml --exclude "old_updates/*" --exclude ".*" --acl public-read --no-progress
	aws_s3 s3 cp "$DMG" "s3://$BUCKET/$LATEST_DMG" --acl public-read --content-type application/x-apple-diskimage --cache-control "no-cache, max-age=0" --no-progress
	aws_s3 s3 cp "$UPDATES/appcast.xml" "s3://$BUCKET/appcast.xml" --acl public-read --content-type application/xml --cache-control "no-cache, max-age=0" --no-progress

	step "Checking the published files"
	for f in appcast.xml "releases/$NAME.zip" "$LATEST_DMG"; do
		curl -fsSI -o /dev/null "$PUBLIC_URL/$f" || { echo "Can't be downloaded: $PUBLIC_URL/$f" >&2; exit 1; }
	done
	curl -fsS "$PUBLIC_URL/appcast.xml" | cmp - "$UPDATES/appcast.xml"
	echo "Published $VERSION (build $BUILD): $PUBLIC_URL/$LATEST_DMG"
	echo "Now create the GitHub release: $REPOSITORY/releases/new?tag=v$VERSION"
	echo "with $DMG, $SYMBOLS and the text in $OUT/github-release.md"
}

case "${1:-}" in
	build) build ;;
	publish) publish ;;
	*) echo "Usage: packaging/macos/release.sh build|publish" >&2; exit 1 ;;
esac
