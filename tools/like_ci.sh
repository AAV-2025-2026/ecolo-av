#!/usr/bin/env bash
# Run tools/test.sh as GitHub's CI sees the repo: a clean checkout of this commit, with no
# models/, no maps/ and nothing else git doesn't track. Catches a test that only passes
# because a file on this computer isn't in git (#84's CI, 19 Dec: the detector's model).
#
# usage: pixi run like-ci [tools/test.sh's arguments]
#
# Commit first: it checks HEAD, not the working tree. The checkout is a temporary git
# worktree, removed at the end; its Rust builds start from nothing, so the first run is
# slow (about half an hour). colcon's tests need a build there too: CI runs those.
# Portable: bash 3.2, no GNU-only flags.
set -euo pipefail
root=$(git -C "$(dirname "$0")/.." rev-parse --show-toplevel)
scratch=$(mktemp -d "${TMPDIR:-/tmp}/aav-like-ci.XXXXXX")
tree="$scratch/aav"
cleanup() {
  git -C "$root" worktree remove --force "$tree" 2>/dev/null || true
  rm -rf "$scratch"
}
trap cleanup EXIT
git -C "$root" worktree add --quiet --detach "$tree" HEAD
echo "like-ci: $(git -C "$tree" log --oneline -1) in $tree, as CI sees it"
# The stand-ins' check sources the built workspace (only ROS's settings are read): borrow
# this computer's, as CI builds first. Build output, never a file the tests may need.
if [[ -d "$root/install" ]]; then ln -s "$root/install" "$tree/install"; fi
cd "$tree"
# The launch files and tests find models/ and maps/ through the project root: point it here.
PIXI_PROJECT_ROOT="$tree" bash tools/test.sh "$@"
