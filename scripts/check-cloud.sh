#!/usr/bin/env bash
# (009a-R17, R19; Docker only, no cluster, no apply) Validates the cloud side offline:
#   1. terraform fmt -check, init -backend=false, validate (infra/), in a pinned hashicorp/terraform image;
#   2. renders the manifests for several variants (transport bridge|rmw_zenoh, cloud sync on|off) with `terraform console`;
#   3. checks the policy rules in scripts/check_cloud_manifests.py (livenessProbe on every container, no privileged or
#      hostPath, no secret values, R19 allow-lists = the two perception topics of contracts/topics.yaml, nothing with mux or
#      cmd_vel) and validates each rendered object with kubeconform (-strict).
#   4. renders the training and twin Job templates with scripts/render-job.sh and checks them the same way.
# Usage: scripts/check-cloud.sh [--update-lock]   (--update-lock rewrites infra/.terraform.lock.hcl for linux and macOS)
# Rendered output goes to .tf-render/ (gitignored). The repo is mounted read-only except infra/ for --update-lock.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TF_IMG="${TF_IMG:-hashicorp/terraform:1.13.5}"
KUBECONFORM_IMG="${KUBECONFORM_IMG:-ghcr.io/yannh/kubeconform:v0.7.0}"
PY_IMG="${PY_IMG:-python:3.13-slim}"
OUT="$REPO/.tf-render"

# name|terraform -var flags
VARIANTS=(
  "bridge-jazzy-cloud-sync|-var=ros_distro=jazzy -var=transport=bridge -var=enable_cloud_sync=true"
  "bridge-lyrical|-var=ros_distro=lyrical -var=transport=bridge -var=weights_url=https://example.invalid/yolo11x.pt"
  "rmw-zenoh-jazzy|-var=ros_distro=jazzy -var=transport=rmw_zenoh -var=allow_unfiltered_rmw_zenoh=true"
)

if [[ "${1:-}" == "--update-lock" ]]; then
  echo ">> updating infra/.terraform.lock.hcl"
  docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$REPO/infra":/work -w /work --entrypoint sh "$TF_IMG" -c '
    terraform init -backend=false -input=false >/dev/null
    terraform providers lock -platform=linux_amd64 -platform=linux_arm64 -platform=darwin_arm64 -platform=darwin_amd64
    rm -rf .terraform'
  exit 0
fi

rm -rf "$OUT"; mkdir -p "$OUT"
echo ">> terraform fmt, init, validate, render ($TF_IMG)"
docker run --rm --user "$(id -u):$(id -g)" -e HOME=/tmp -v "$REPO":/repo:ro -v "$OUT":/out -e TF_IN_AUTOMATION=1 --entrypoint sh "$TF_IMG" -c '
  set -eu; set -o pipefail
  mkdir /tmp/work && cp -r /repo/infra /repo/deploy /tmp/work/ && cd /tmp/work/infra
  terraform fmt -check -recursive -diff
  terraform init -backend=false -input=false >/dev/null
  terraform validate
  for spec in "$@"; do
    name="${spec%%|*}"; flags="${spec#*|}"
    echo "jsonencode(module.workloads.manifests)" | terraform console $flags > "/out/$name.raw"
  done

  # The rmw_zenoh gate is a variable validation: console evaluates it, so it must refuse without the flag and accept with it.
  if echo "local.x" | terraform console -var=transport=rmw_zenoh >/tmp/gate.out 2>&1; then
    echo "FAIL: transport=rmw_zenoh was accepted without allow_unfiltered_rmw_zenoh"; exit 1
  fi
  grep -q "violates 009a-R19" /tmp/gate.out || { echo "FAIL: gate refused for another reason"; cat /tmp/gate.out; exit 1; }
  echo "1+1" | terraform console -var=transport=rmw_zenoh -var=allow_unfiltered_rmw_zenoh=true >/dev/null
  echo "1+1" | terraform console -var=transport=bridge >/dev/null
  echo "rmw_zenoh gate: refused without the flag, accepted with it"
' sh "${VARIANTS[@]}"

echo ">> failing examples of the mosquitto copy check"
docker run --rm --user "$(id -u):$(id -g)" -v "$REPO":/repo:ro "$PY_IMG" python3 -I -B /repo/scripts/test_check_mosquitto_copy.py

echo ">> policy checks and object split ($PY_IMG)"
docker run --rm --user "$(id -u):$(id -g)" -v "$REPO":/repo:ro -v "$OUT":/out "$PY_IMG" python3 -I /repo/scripts/check_cloud_manifests.py \
  /out /repo/specs/000-system/contracts/topics.yaml /repo/deploy/bridge

echo ">> training and twin Job templates (009b-R14, R15)"
mkdir -p "$OUT/objects/jobs"
for kind in training twin; do
  TF_IMG="$TF_IMG" PY_IMG="$PY_IMG" "$REPO/scripts/render-job.sh" "$kind" 20261201-120000_check >"$OUT/objects/jobs/$kind.json"
done
docker run --rm --user "$(id -u):$(id -g)" -v "$REPO":/repo:ro -v "$OUT":/out:ro "$PY_IMG" python3 -I /repo/scripts/check_cloud_manifests.py \
  --jobs /out/objects/jobs

echo ">> kubeconform ($KUBECONFORM_IMG)"
docker run --rm -v "$OUT":/out:ro "$KUBECONFORM_IMG" -strict -summary -kubernetes-version 1.31.0 /out/objects

echo ">> cloud checks passed"
