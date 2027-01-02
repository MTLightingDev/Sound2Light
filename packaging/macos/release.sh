#!/bin/bash
# Creates a macOS release: a DMG for the GitHub release, and an update for installed copies (Sparkle).
#
#   packaging/macos/release.sh build     tests, builds, signs and notarizes. Nothing is published.
#   packaging/macos/release.sh check     tells if "publish" can start. Nothing is published.
#   packaging/macos/release.sh publish   uploads exactly the files made by "build"
#
# "publish" only works after the release pull request was merged, all tests passed and GitHub created the tag, and only
# if the app was built from the same files as the tag. GitHub then takes the DMG from the bucket for its release.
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
SOURCE="$OUT/source.txt"      # identifies the files the app was built from
step() { echo; echo "== $*"; }

# Everything that ends up in the app. Other files, such as the documentation, can change after the build.
INPUTS=(CMakeLists.txt cmake LICENSE.txt src third_party packaging/CheckPackage.cmake packaging/licenses packaging/macos/licenses
	packaging/macos/Info.plist.in packaging/macos/Package.cmake packaging/macos/Sound2Light.entitlements
	packaging/macos/sparkle.pub packaging/macos/release.env)
source_of() { git ls-tree -r "$1" -- "${INPUTS[@]}" | shasum -a 256 | cut -d' ' -f1; }

# The same for the files in the folder, committed or not. Uses its own index, so nothing is staged.
source_of_folder() {
	local folder tree
	folder=$(mktemp -d)
	GIT_INDEX_FILE="$folder/index" git read-tree HEAD
	GIT_INDEX_FILE="$folder/index" git add -A -- "${INPUTS[@]}"
	tree=$(GIT_INDEX_FILE="$folder/index" git write-tree)
	rm -rf "$folder"
	source_of "$tree"
}

build() {
	# One number for this release, see "Build numbers" in doc/building.md. cmake/BuildStamp.cmake also refuses uncommitted code.
	export APP_BUILD_CHANNEL=release APP_BUILD_NUMBER; APP_BUILD_NUMBER=$(date -u +%Y%m%d%H%M%S)
	[ -z "$(git status --porcelain -- . ':(exclude).run')" ] || {
		echo "Commit the changes first. A release is only built from committed code." >&2; exit 1; }

	step "Checking keys"
	[ "$("$SPARKLE/generate_keys" --account "$KEY_ACCOUNT" -p)" = "$(head -1 packaging/macos/sparkle.pub)" ] || {
		echo "The update key in the login keychain (account $KEY_ACCOUNT) isn't the one in sparkle.pub." >&2; exit 1; }
	ID=$(security find-identity -v -p codesigning | sed -n 's/.*"\(Developer ID Application: .*\)"/\1/p' | head -1)
	[ -n "$ID" ] || { echo "No Developer ID Application certificate" >&2; exit 1; }
	xcrun notarytool history --keychain-profile "$NOTARY_PROFILE" >/dev/null || { echo "No access to notarization" >&2; exit 1; }

	step "Building and testing $VERSION"
	local built_from; built_from=$(source_of_folder)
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
	[ "$BUILD" = "$APP_BUILD_NUMBER" ] && grep -qaF "$VERSION+$BUILD." "$APP/Contents/MacOS/Sound2Light" || {
		echo "The app doesn't have the build number $APP_BUILD_NUMBER" >&2; exit 1; }

	step "Keeping the debug symbols"
	DSYM="$OUT/Sound2Light.dSYM"
	dsymutil build-release/Sound2Light.app/Contents/MacOS/Sound2Light -o "$DSYM"
	uuid() { dwarfdump --uuid "$1" | awk '{ print $2 }'; }
	[ -n "$(uuid "$DSYM")" ] && [ "$(uuid "$DSYM")" = "$(uuid "$APP/Contents/MacOS/Sound2Light")" ] || {
		echo "The debug symbols don't belong to the packaged app" >&2; exit 1; }
	ditto -c -k --keepParent "$DSYM" "$SYMBOLS"
	rm -rf "$DSYM"

	ditto -c -k --sequesterRsrc --keepParent "$APP" "$OUT/Sound2Light-$VERSION-$BUILD.zip"

	[ "$(source_of_folder)" = "$built_from" ] || { echo "The source changed during the build. Build again." >&2; exit 1; }
	echo "$built_from" > "$SOURCE"
	echo; echo "Ready in $OUT, nothing is published yet:"; ls "$OUT"
}

check() {
	step "Checking $VERSION"
	ZIP=$(ls "$OUT"/Sound2Light-"$VERSION"-*.zip)
	NAME=$(basename "$ZIP" .zip); BUILD=${NAME##*-}
	[ -s "$SOURCE" ] || { echo "$SOURCE is missing. Build again." >&2; exit 1; }

	# GitHub creates the tag after the release pull request was merged and all tests passed. It is only read here.
	[ -n "$(git ls-remote origin "refs/tags/v$VERSION")" ] || {
		echo "Not yet: GitHub has no tag v$VERSION. Merge the release pull request, then wait for the tests." >&2; exit 3; }
	git fetch --quiet --no-tags origin "refs/tags/v$VERSION"
	TAG=$(git rev-parse 'FETCH_HEAD^{commit}')
	[ "$(source_of "$TAG")" = "$(cat "$SOURCE")" ] || {
		echo "The app was built from other files than the tag v$VERSION. Check out the tag, build and test again." >&2; exit 1; }
	packaging/macos/check-dmg.sh "$DMG" "$VERSION" "$BUILD"
	if curl -fsS "$PUBLIC_URL/appcast.xml" | grep -F "<sparkle:shortVersionString>$VERSION<" >/dev/null; then
		echo "Version $VERSION is already published. Nothing to do."; exit 0
	fi
}

publish() {
	check
	aws_s3 s3 ls "s3://$BUCKET/" >/dev/null || { echo "Can't reach the bucket, see doc/building.md" >&2; exit 1; }

	step "Fetching the published releases"
	mkdir -p "$UPDATES"
	aws_s3 s3 sync "s3://$BUCKET/releases/" "$UPDATES/" --delete --exclude appcast.xml --exclude "old_updates/*" --no-progress
	rm -f "$UPDATES/appcast.xml"
	if aws_s3 s3 ls "s3://$BUCKET/" | awk '$NF == "appcast.xml" { found = 1 } END { exit !found }'; then
		aws_s3 s3 cp "s3://$BUCKET/appcast.xml" "$UPDATES/appcast.xml" --no-progress
	fi

	step "Adding the update to appcast.xml"
	cp "$ZIP" "$UPDATES/"; git show "$TAG:$NOTES" > "$UPDATES/$NAME.md"
	# generate_keys made the key, so macOS lets it read it without asking. The copy is deleted right after.
	K=$(mktemp -d); trap 'rm -rf "$K"' EXIT
	"$SPARKLE/generate_keys" --account "$KEY_ACCOUNT" -x "$K/key" >/dev/null
	"$SPARKLE/generate_appcast" --ed-key-file "$K/key" --download-url-prefix "$PUBLIC_URL/releases/" \
		--embed-release-notes --maximum-deltas 3 -o "$UPDATES/appcast.xml" "$UPDATES"

	# lets GitHub check the DMG without a Mac, see check-download.sh
	local new="$K/new" sum="$K/new/$LATEST_DMG.sha256"
	mkdir "$new"; cp "$DMG" "$new/$LATEST_DMG"
	(cd "$OUT" && shasum -a 256 "$(basename "$DMG")") > "$sum"
	"$SPARKLE/sign_update" --ed-key-file "$K/key" --disable-signing-warning -p "$sum" > "$sum.sig"
	rm "$K/key"
	PUBLIC_URL="file://$new" packaging/macos/check-download.sh "$VERSION" "$K/before"   # before anything is uploaded
	grep -q "<sparkle:version>$BUILD<" "$UPDATES/appcast.xml" && grep -q "$NAME.zip.*edSignature" "$UPDATES/appcast.xml" || {
		echo "The new version isn't in appcast.xml, or not signed" >&2; exit 1; }

	step "Uploading"
	# appcast.xml last, so that no Mac sees an update before it exists
	aws_s3 s3 sync "$UPDATES/" "s3://$BUCKET/releases/" --exclude appcast.xml --exclude "old_updates/*" --exclude ".*" --acl public-read --no-progress
	aws_s3 s3 cp "$DMG" "s3://$BUCKET/$LATEST_DMG" --acl public-read --content-type application/x-apple-diskimage --cache-control "no-cache, max-age=0" --no-progress
	aws_s3 s3 cp "$sum" "s3://$BUCKET/$LATEST_DMG.sha256" --acl public-read --content-type text/plain --cache-control "no-cache, max-age=0" --no-progress
	aws_s3 s3 cp "$sum.sig" "s3://$BUCKET/$LATEST_DMG.sha256.sig" --acl public-read --content-type text/plain --cache-control "no-cache, max-age=0" --no-progress
	aws_s3 s3 cp "$UPDATES/appcast.xml" "s3://$BUCKET/appcast.xml" --acl public-read --content-type application/xml --cache-control "no-cache, max-age=0" --no-progress

	step "Checking the published files"
	for f in appcast.xml "releases/$NAME.zip" "$LATEST_DMG"; do
		curl -fsSI -o /dev/null "$PUBLIC_URL/$f" || { echo "Can't be downloaded: $PUBLIC_URL/$f" >&2; exit 1; }
	done
	curl -fsS "$PUBLIC_URL/appcast.xml" | cmp - "$UPDATES/appcast.xml"
	packaging/macos/check-download.sh "$VERSION" "$K/after"
	cmp "$K/after/$(basename "$DMG")" "$DMG"
	echo "Published $VERSION (build $BUILD): $PUBLIC_URL/$LATEST_DMG"
	echo "GitHub now adds the DMG to its release: $REPOSITORY/actions/workflows/release.yml"
	echo "Keep $SYMBOLS. It is needed to read crash reports, and exists only here."
}

case "${1:-}" in
	build) build ;;
	check) check; echo "Ready to publish" ;;
	publish) publish ;;
	*) echo "Usage: packaging/macos/release.sh build|check|publish" >&2; exit 1 ;;
esac
