#!/usr/bin/env bash
# Live check of the cloud-cycle storage and wiring on plain Docker (no cluster, no host network): MinIO anonymous prefix and
# If-None-Match (009b-R17, R06), Mosquitto ACL (R17), DynamoDB Local, the bucket init script, ingestion (R11), trap generator (R12).
# The containers run with the securityContext of the manifests: read-only root, tmpfs /tmp, no capabilities, no-new-privileges,
# non-root user (tmpfs /tmp is exec: DynamoDB Local loads a native SQLite library from it). Everything is on a private network and removed at exit. Builds the two service images locally (never on CI).
# Image pins: keep in step with infra/modules/workloads/variables.tf and IMAGES_ALL in scripts/setup_env.sh.
set -euo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
MINIO="${MINIO_IMAGE:-bitnamilegacy/minio:2025.7.23-debian-12-r5}"
MC="${MC_IMAGE:-bitnamilegacy/minio-client:2025.7.21-debian-12-r3}"
DDB="${DDB_IMAGE:-amazon/dynamodb-local:3.3.2}"
MOSQ="${MOSQUITTO_IMAGE:-eclipse-mosquitto:2.0.20}"
CURL="${CURL_IMAGE:-curlimages/curl:8.11.1}"
P=cloudlive-$$; NET=$P-net; FAIL=0
SEC=(--read-only --tmpfs /tmp:exec --cap-drop ALL --security-opt no-new-privileges --label vacuum-cloud-live=1)
WORK="$(mktemp -d)"
cleanup() { docker ps -aq --filter label=vacuum-cloud-live=1 --filter "name=$P-" | xargs -r docker rm -f >/dev/null 2>&1 || true
            docker volume rm "$P-minio-data" "$P-ddb-data" >/dev/null 2>&1 || true
            docker network rm "$NET" >/dev/null 2>&1 || true; rm -rf "$WORK"; }
[[ -n "${KEEP:-}" ]] || trap cleanup EXIT
ok()  { echo "  PASS $*"; }
bad() { echo "  FAIL $*"; FAIL=1; }
expect() { [[ "$2" == "$3" ]] && ok "$1 ($2)" || bad "$1: expected $3, got $2"; }
code() { docker run --rm --network "$NET" --label vacuum-cloud-live=1 "$CURL" -s -o /dev/null -w '%{http_code}' "$@"; }

docker network create --label vacuum-cloud-live=1 "$NET" >/dev/null
SECRET_USER=livecheck; SECRET_PASS="live-$(od -An -N8 -tx1 /dev/urandom | tr -d ' \n')"   # throwaway, only for this run

echo ">> MinIO, bucket init Job script"
mkdir -p "$WORK/mosq"; docker volume create --label vacuum-cloud-live=1 "$P-minio-data" >/dev/null; docker volume create --label vacuum-cloud-live=1 "$P-ddb-data" >/dev/null
# fresh volumes are root-owned; in the cluster the pod fsGroup does this
docker run --rm --user 0 --label vacuum-cloud-live=1 -v "$P-minio-data":/m -v "$P-ddb-data":/d --entrypoint sh "$MC" -c 'chown 1001 /m; chown 1000 /d'
docker run -d --name $P-minio --network "$NET" --network-alias minio "${SEC[@]}" --user 1001 -v "$P-minio-data":/data \
  -e MINIO_ROOT_USER="$SECRET_USER" -e MINIO_ROOT_PASSWORD="$SECRET_PASS" "$MINIO" \
  minio server /data --console-address :9001 --config-dir /tmp/minio-config >/dev/null
init() { docker run --rm --name $P-init-$1 --network "$NET" "${SEC[@]}" --user 1001 -e MC_CONFIG_DIR=/tmp/mc -e S3_ENDPOINT=http://minio:9000 \
  -e MINIO_ROOT_USER="$SECRET_USER" -e MINIO_ROOT_PASSWORD="$SECRET_PASS" -e POLICY_FILE=/policy/policies-anonymous.json \
  -v "$REPO/deploy/cloud/init":/policy:ro --entrypoint sh "$MC" /policy/init-buckets.sh; }
init 1 | tail -n 1; init 2 | tail -n 1; ok "init script runs twice (idempotent)"

S3=(docker run --rm --network "$NET" "${SEC[@]}" --user 1001 -e MC_CONFIG_DIR=/tmp/mc -e SU="$SECRET_USER" -e SP="$SECRET_PASS" --entrypoint sh "$MC" -c)
"${S3[@]}" 'mc alias set l http://minio:9000 "$SU" "$SP" >/dev/null
  echo one | mc pipe l/policies/approved/escape_policy.json >/dev/null; echo hash | mc pipe l/policies/approved/escape_policy.json.sha256 >/dev/null
  echo cand | mc pipe l/policies/candidates/run1/escape_policy.json >/dev/null; echo x | mc pipe l/traps/stuck/t.json >/dev/null
  mc version info l/policies; mc anonymous get-json l/policies' | sed 's/^/    /'
echo ">> anonymous access"
U=http://minio:9000
expect "anonymous GET policies/approved/escape_policy.json" "$(code $U/policies/approved/escape_policy.json)" 200
expect "anonymous GET approved .sha256" "$(code $U/policies/approved/escape_policy.json.sha256)" 200
expect "anonymous GET policies/candidates/" "$(code $U/policies/candidates/run1/escape_policy.json)" 403
expect "anonymous GET traps/" "$(code $U/traps/stuck/t.json)" 403
expect "anonymous LIST policies" "$(code "$U/policies/?list-type=2")" 403
expect "anonymous LIST policies prefix approved/" "$(code "$U/policies/?list-type=2&prefix=approved/")" 403
expect "anonymous PUT approved/" "$(code -X PUT --data x $U/policies/approved/evil.json)" 403
expect "anonymous DELETE approved/" "$(code -X DELETE $U/policies/approved/escape_policy.json)" 403
ETAG="$(docker run --rm --network "$NET" --label vacuum-cloud-live=1 "$CURL" -sI $U/policies/approved/escape_policy.json | tr -d '\r' | awk -F': ' 'tolower($1)=="etag"{print $2}')"
echo "    ETag as returned: $ETAG"
expect "If-None-Match with the ETag as returned (quoted)" "$(code -H "If-None-Match: $ETAG" $U/policies/approved/escape_policy.json)" 304
expect "If-None-Match with the ETag unquoted" "$(code -H "If-None-Match: ${ETAG//\"/}" $U/policies/approved/escape_policy.json)" 304
expect "If-None-Match with another ETag" "$(code -H 'If-None-Match: "0123"' $U/policies/approved/escape_policy.json)" 200
"${S3[@]}" 'mc alias set l http://minio:9000 "$SU" "$SP" >/dev/null; echo two | mc pipe l/policies/approved/escape_policy.json >/dev/null'
expect "after a new object, the old ETag gives 200" "$(code -H "If-None-Match: $ETAG" $U/policies/approved/escape_policy.json)" 200

echo ">> Mosquitto with the ACL, DynamoDB Local"
docker run --rm --user "$(id -u):$(id -g)" -v "$WORK/mosq":/w --label vacuum-cloud-live=1 --entrypoint sh "$MOSQ" -c \
  "touch /w/passwd && mosquitto_passwd -b /w/passwd ingestion ing-pass && mosquitto_passwd -b /w/passwd robot1 rob-pass"
cp "$REPO/deploy/cloud/init/mosquitto-acl.conf" "$WORK/mosq/acl"
printf 'listener 1883\nallow_anonymous false\npassword_file /mosquitto/secret/passwd\nacl_file /mosquitto/config/acl\npersistence true\npersistence_location /tmp/\n' > "$WORK/mosq/mosquitto.conf"
chmod 644 "$WORK/mosq/"*; chmod 755 "$WORK/mosq"
docker run -d --name $P-mosq --network "$NET" --network-alias mosquitto "${SEC[@]}" --user 1883 -v "$WORK/mosq/mosquitto.conf":/mosquitto/config/mosquitto.conf:ro \
  -v "$WORK/mosq/acl":/mosquitto/config/acl:ro -v "$WORK/mosq/passwd":/mosquitto/secret/passwd:ro "$MOSQ" >/dev/null
docker run -d --name $P-ddb --network "$NET" --network-alias dynamodb "${SEC[@]}" --user 1000 -v "$P-ddb-data":/data "$DDB" \
  -jar DynamoDBLocal.jar -sharedDb -dbPath /data >/dev/null
sleep 5
docker logs $P-mosq 2>&1 | grep -iE "error|warning" | head -3 | sed 's/^/    mosquitto: /' || true
docker logs $P-ddb 2>&1 | tail -n 3 | sed 's/^/    dynamodb: /'

echo ">> ingestion and trap generator images (built locally)"
docker build -q -f "$REPO/deploy/cloud/ingestion/Dockerfile" -t vacuum-cloud-ingestion:local "$REPO" >/dev/null
docker build -q -f "$REPO/deploy/cloud/trap_generator/Dockerfile" -t vacuum-cloud-trap-generator:local "$REPO" >/dev/null
ENVS=(-e S3_ENDPOINT=http://minio:9000 -e S3_ACCESS_KEY="$SECRET_USER" -e S3_SECRET_KEY="$SECRET_PASS" -e DYNAMODB_ENDPOINT=http://dynamodb:8000
      -e AWS_ACCESS_KEY_ID=x -e AWS_SECRET_ACCESS_KEY=x -e AWS_DEFAULT_REGION=us-east-1 -e MQTT_HOST=mosquitto)
docker run -d --name $P-ingest --network "$NET" "${SEC[@]}" --user 10001 "${ENVS[@]}" -e MQTT_USER=ingestion -e MQTT_PASSWORD=ing-pass \
  vacuum-cloud-ingestion:local >/dev/null
sleep 6
PY=(docker run --rm --network "$NET" --label vacuum-cloud-live=1 --user 10001 --read-only --tmpfs /tmp --cap-drop ALL "${ENVS[@]}" -e PYTHONDONTWRITEBYTECODE=1
    -v "$REPO/deploy/cloud/live_check.py":/live_check.py:ro --entrypoint python3)
OUT="$("${PY[@]}" -e MQTT_USER=robot1 -e MQTT_PASSWORD=rob-pass vacuum-cloud-ingestion:local /live_check.py publish)"
echo "    publish: $OUT"
sleep 4
"${PY[@]}" vacuum-cloud-ingestion:local /live_check.py verify && ok "ingestion: 1 raw object, 1 index item, duplicate dropped, 1 rejected, other prefix not stored" || bad "ingestion verify"
docker logs $P-ingest 2>&1 | grep '"event": "handled"' | sed 's/^/    /'
docker ps --filter "name=$P-ingest" --format '{{.Status}}' | grep -q Up && ok "ingestion still running" || bad "ingestion exited"

echo ">> trap generator"
TG=(docker run --rm --network "$NET" --label vacuum-cloud-live=1 "${SEC[@]}" --user 10001 "${ENVS[@]}" vacuum-cloud-trap-generator:local)
"${TG[@]}" | tail -n 1; "${TG[@]}" | tail -n 1
"${PY[@]}" vacuum-cloud-ingestion:local /live_check.py traps
[[ $FAIL -eq 0 ]] && echo ">> live checks passed" || { echo ">> live checks FAILED"; exit 1; }
