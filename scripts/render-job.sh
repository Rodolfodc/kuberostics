#!/usr/bin/env bash
# (009b-R14, R15) Renders deploy/k8s/{training,twin}-job.yaml.tpl to one JSON manifest on stdout. Docker only, no cluster.
# Usage: scripts/render-job.sh training|twin <run_id> [command...]      (default command: the owner's entry point in rl/)
#   scripts/render-job.sh training 20261201-ppo | tools/k3s.sh create -f -      # submitting asks for confirmation
# Environment: JOB_IMAGE, JOB_CPU_LIMIT, JOB_MEMORY_LIMIT, JOB_DEADLINE_S, JOB_NAMESPACE, JOB_GIT_SHA, JOB_MINIO_SECRET.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
TF_IMG="${TF_IMG:-hashicorp/terraform:1.13.5}"
PY_IMG="${PY_IMG:-python:3.13-slim}"

usage() { echo "usage: $0 training|twin <run_id> [command...]" >&2; exit 2; }
[[ $# -ge 2 ]] || usage
KIND="$1"; RUN_ID="$2"; shift 2
case "$KIND" in
  training) ENTRY=train_job.py; CPU=4; MEM=4Gi; DEADLINE=21600;;
  twin)     ENTRY=twin_job.py;  CPU=2; MEM=2Gi; DEADLINE=3600;;
  *) usage;;
esac
[[ $# -gt 0 ]] || set -- python3 "/repo/rl/scripts/$ENTRY"

WORK="$(mktemp -d)"
trap 'rm -rf "$WORK"' EXIT

# template variables as JSON (validates the run id and derives a DNS-1123 Job name from it)
docker run --rm -i \
  -e KIND="$KIND" -e RUN_ID="$RUN_ID" -e NAMESPACE="${JOB_NAMESPACE:-vacuum-cloud}" -e IMAGE="${JOB_IMAGE:-vacuum-cloud-rl:local}" \
  -e CPU="${JOB_CPU_LIMIT:-$CPU}" -e MEM="${JOB_MEMORY_LIMIT:-$MEM}" -e DEADLINE="${JOB_DEADLINE_S:-$DEADLINE}" \
  -e GIT_SHA="${JOB_GIT_SHA:-$(git -C "$REPO" rev-parse HEAD 2>/dev/null || echo unknown)}" \
  -e MINIO_SECRET="${JOB_MINIO_SECRET:-policy-store-credentials}" \
  "$PY_IMG" python3 -I -c '
import hashlib, json, os, re, sys
e = os.environ
run_id = e["RUN_ID"]
if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_.-]{0,127}", run_id):   # the same rule as the approval dashboard
    sys.exit("invalid run id %r" % run_id)
slug = re.sub(r"[^a-z0-9]+", "-", run_id.lower())[:40].strip("-")
name = "%s-%s-%s" % (e["KIND"], slug, hashlib.sha256(run_id.encode()).hexdigest()[:6])
print(json.dumps({"job_name": name, "run_id": run_id, "namespace": e["NAMESPACE"], "image": e["IMAGE"], "cpu_limit": e["CPU"],
                  "memory_limit": e["MEM"], "deadline_seconds": int(e["DEADLINE"]), "git_sha": e["GIT_SHA"],
                  "minio_secret_name": e["MINIO_SECRET"], "command": sys.argv[1:]}))
' "$@" >"$WORK/vars.json"

# Terraform's templatefile, the renderer of the other templates in deploy/k8s
echo 'jsonencode(yamldecode(templatefile("/tpl/job.yaml.tpl", jsondecode(file("/vars.json")))))' |
  docker run --rm -i --network none --user "$(id -u):$(id -g)" -e HOME=/tmp -w /tmp \
    -v "$REPO/deploy/k8s/$KIND-job.yaml.tpl":/tpl/job.yaml.tpl:ro -v "$WORK/vars.json":/vars.json:ro \
    --entrypoint terraform "$TF_IMG" console >"$WORK/rendered"

# console prints a quoted string: undo the quoting
docker run --rm -i "$PY_IMG" python3 -I -c 'import json, sys; print(json.dumps(json.loads(json.loads(sys.stdin.read())), indent=1))' <"$WORK/rendered"
