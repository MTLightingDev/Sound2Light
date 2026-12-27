#!/bin/bash
# Checks that everything a release needs is there. Used for pull requests with the label "release", see
# "Making a release" in doc/building.md. Can also be run by hand.
set -euo pipefail
cd "$(dirname "$0")/.."

ok=true
problem() { echo "${GITHUB_ACTIONS:+::error::}$1"; ok=false; }

VERSION=$(sed -n 's/.*VERSION_STRING = "\([0-9.]*\)".*/\1/p' src/versionInfo.h)
[[ "$VERSION" =~ ^[1-9][0-9]*\.[0-9]+\.[0-9]+$ ]] || { problem "VERSION_STRING in src/versionInfo.h has to look like 1.0.1"; exit 1; }

number() { local IFS=.; set -- $1; echo $(($1 * 1000000 + $2 * 1000 + $3)); }
TAGS=$(git ls-remote --tags origin 'v*' | sed -n 's|.*refs/tags/v\([0-9]*\.[0-9]*\.[0-9]*\)$|\1|p')
for tag in $TAGS; do
	[ "$(number "$VERSION")" -gt "$(number "$tag")" ] || problem "Version $VERSION isn't higher than the released version $tag"
done

[ -s "doc/releases/$VERSION.md" ] || problem "The release notes are missing: doc/releases/$VERSION.md"
grep -q "^### Version $VERSION " doc/s2l_changelog.md || problem "Version $VERSION isn't in doc/s2l_changelog.md"
MESSAGE=$(python3 packaging/windows/store/submit.py --check 2>&1) || problem "Store listing: $MESSAGE"

$ok || exit 1
echo "Version $VERSION is ready for a release"
