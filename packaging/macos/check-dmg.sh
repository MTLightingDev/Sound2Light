#!/bin/bash
# Checks that a downloaded DMG really is a release: our signature, notarized by Apple, and the right version.
#
#   packaging/macos/check-dmg.sh <file.dmg> <version>
set -euo pipefail
DMG=$1; VERSION=$2
TEAM=JBDA4N9ASL   # the Apple team that signs Sound2Light. It is part of every signature, so not secret.
OURS="=anchor apple generic and certificate leaf[subject.OU] = \"$TEAM\""

codesign --verify -R "$OURS" "$DMG"
xcrun stapler validate -q "$DMG"
spctl --assess --type open --context context:primary-signature "$DMG"

FOLDER=$(mktemp -d)
trap 'hdiutil detach -quiet "$FOLDER" || true; rmdir "$FOLDER"' EXIT
hdiutil attach -quiet -nobrowse -readonly -mountpoint "$FOLDER" "$DMG"
APP="$FOLDER/Sound2Light.app"
codesign --verify --deep --strict -R "$OURS" "$APP"
FOUND=$(plutil -extract CFBundleShortVersionString raw "$APP/Contents/Info.plist")
[ "$FOUND" = "$VERSION" ] || { echo "This is version $FOUND, not $VERSION" >&2; exit 1; }
echo "$(basename "$DMG") is version $VERSION, signed by $TEAM and notarized"
