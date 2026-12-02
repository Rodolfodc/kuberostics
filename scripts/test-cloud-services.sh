#!/usr/bin/env bash
# Unit tests of the cloud services (deploy/cloud/ingestion, trap_generator, approval; 009b-R11, R12, R13, R16) in a Python container:
# no broker, no MinIO, no cluster. Each directory runs in its own pytest process (same module names inside).
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
for d in ingestion trap_generator approval; do
  echo ">> deploy/cloud/$d"
  docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 -v "$REPO":/repo:ro -w /tmp \
    "${PY_IMG:-python:3.13-slim}" sh -c "pip install -q --user --no-warn-script-location pytest jsonschema 2>&1 | grep -v notice || true; python3 -m pytest -q -p no:cacheprovider /repo/deploy/cloud/$d"
done
