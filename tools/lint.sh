#!/usr/bin/env bash
# Check our Python against ROS's own style rules (ament_flake8 and ament_pep257).
# Whole folders, the inherited packages too, so a new package is never left out.
# Needs a ROS environment: `pixi run lint`, or source ROS first.
set -e
cd "$(dirname "$0")/.."
OURS=(ros tools firmware/can firmware/spine)
# Only the files git knows (and new ones it would): walking the folders meant 150,000 of
# Cargo's build files too, 10 minutes on a Mac (10 Dec).
files=()
while IFS= read -r file; do
  [ -f "$file" ] && files+=("$file")
done < <(git ls-files --cached --others --exclude-standard -- "${OURS[@]}" | grep '\.py$' | sort -u)
[ ${#files[@]} -gt 100 ] || { echo "lint: only ${#files[@]} Python files found" >&2; exit 1; }
ament_flake8 "${files[@]}"
ament_pep257 "${files[@]}"
