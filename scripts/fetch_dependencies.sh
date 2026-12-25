#!/usr/bin/env bash
# Fetch the third-party ROS packages into src/external/ and apply our changes to them.
# Needs git and vcstool (python3-vcstool).
set -euo pipefail

root=$(cd "$(dirname "$0")/.." && pwd)
external=$root/src/external

if [ -d "$external" ]; then
  echo "$external already exists. Delete it to fetch the packages again." >&2
  exit 1
fi
mkdir -p "$external"
vcs import --shallow --input "$root/third_party/dependencies.repos" "$external"

for patch in "$root"/third_party/patches/*.patch; do
  package=$(basename "$patch" .patch)
  git -C "$external/$package" apply --whitespace=nowarn "$patch"
  echo "$package: patched"
done
