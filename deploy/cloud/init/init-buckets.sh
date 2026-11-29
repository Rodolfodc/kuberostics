#!/bin/sh
# Bucket init of the cloud cycle (009b-R17, R18). Idempotent. Runs in the minio-client image (mc), as a Kubernetes Job and in
# scripts/check-cloud-live.sh.  Env: S3_ENDPOINT, MINIO_ROOT_USER, MINIO_ROOT_PASSWORD; file /policy/policies-anonymous.json.
set -eu
export MC_CONFIG_DIR="${MC_CONFIG_DIR:-/tmp/mc}"
n=0
until mc alias set local "$S3_ENDPOINT" "$MINIO_ROOT_USER" "$MINIO_ROOT_PASSWORD" >/dev/null 2>&1; do
  n=$((n + 1)); [ "$n" -le 60 ] || { echo "MinIO not reachable at $S3_ENDPOINT" >&2; exit 1; }
  sleep 2
done
for b in stuck-raw stuck-rejected traps policies; do
  mc mb --ignore-existing "local/$b"
  mc anonymous set none "local/$b" >/dev/null
done
mc version enable local/policies
# Anonymous read of policies/approved/ only (so the robot downloads with the standard library and no signing). Nothing else is anonymous.
mc anonymous set-json "${POLICY_FILE:-/policy/policies-anonymous.json}" local/policies
echo "buckets ready"
