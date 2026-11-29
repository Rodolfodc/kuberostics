#!/usr/bin/env bash
# Builds the detector image LOCALLY (never on GitHub Actions: about 5 GB with torch) as vacuum-detector:<distro>.
# Usage: scripts/build-detector-local.sh [--distro jazzy|lyrical] [--src-ref GIT_REF]
# --src-ref takes src/vacuum_interfaces and src/vacuum_detection from another commit (default: the working tree). Use it while the
# detector, projector and lifecycle fixes are not on the branch being built (for example origin/fix/detection-lifecycle); the
# resulting source sha is printed and goes into the measurement note. The context is a scratch copy: nothing is written to the repo.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
DISTRO=jazzy REF="" TAG_SUFFIX=""
while [[ $# -gt 0 ]]; do
  case "$1" in
    --distro) DISTRO="$2"; shift 2;;
    --src-ref) REF="$2"; shift 2;;
    --tag-suffix) TAG_SUFFIX="$2"; shift 2;;   # e.g. -pr68 to keep another tag next to vacuum-detector:<distro>
    *) echo "unknown arg $1" >&2; exit 2;;
  esac
done
CTX="$(mktemp -d)"; trap 'rm -rf "$CTX"' EXIT
git -C "$REPO" archive HEAD docker/detector src/vacuum_interfaces src/vacuum_detection | tar -x -C "$CTX"
if [[ -n "$REF" ]]; then
  rm -rf "$CTX/src/vacuum_interfaces" "$CTX/src/vacuum_detection"
  git -C "$REPO" archive "$REF" src/vacuum_interfaces src/vacuum_detection | tar -x -C "$CTX"
  echo "source of src/vacuum_interfaces and src/vacuum_detection: $(git -C "$REPO" rev-parse "$REF")"
fi
docker build -f "$CTX/docker/detector/Dockerfile" --build-arg ROS_DISTRO="$DISTRO" -t "vacuum-detector:${DISTRO}${TAG_SUFFIX}" "$CTX"
echo "built vacuum-detector:${DISTRO}${TAG_SUFFIX}"
