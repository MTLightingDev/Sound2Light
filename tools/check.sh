#!/bin/bash
# Builds, tests and packages on this Mac. Windows and Linux are only built on GitHub.
# In CLion, choose "Check before pushing". GitHub only repeats this for pull requests with the label "release".
set -euo pipefail
export PATH="/opt/homebrew/bin:/usr/local/bin:$PATH"   # CLion doesn't have it when started from the Dock
cd "$(dirname "$0")/.."
step() { echo; echo "== $*"; }

# Identifies the files in the folder, committed or not. Uses its own index, so nothing is staged.
files() {
  local folder; folder=$(mktemp -d)
  GIT_INDEX_FILE="$folder/index" git read-tree HEAD
  GIT_INDEX_FILE="$folder/index" git add -u
  # new files too, except CLion's own settings
  git ls-files -z --others --exclude-standard --exclude=.idea/ | GIT_INDEX_FILE="$folder/index" git update-index -z --add --stdin
  GIT_INDEX_FILE="$folder/index" git write-tree
  rm -rf "$folder"
}
before=$(files)

step "Building"
cmake -S . -B build-check -DCMAKE_BUILD_TYPE=Release > /dev/null
cmake --build build-check --parallel 8

step "Testing"
ctest --test-dir build-check --output-on-failure   # one at a time: some depend on timing

step "Packaging"
cmake --build build-check --target package_app

[ "$(files)" = "$before" ] || { echo "Files changed during the check. Run it again." >&2; exit 1; }
echo "$before" > "$(git rev-parse --absolute-git-dir)/check-passed"   # read by hooks/pre-push
echo; echo "All checks passed."
