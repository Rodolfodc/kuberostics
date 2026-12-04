#!/usr/bin/env bash
# Read-only security verification of the local K3s cloud cluster (docs/demo/cloud-explained.md section 9).
# Usage: scripts/security-check.sh [out.html]      (default: local-logs/security-report.html; raw JSON lines beside it)
# Uses tools/k3s.sh with read-only kubectl verbs (get, auth can-i) and anonymous HTTP GET probes of the S3 NodePort. It never
# applies, deletes, patches, restarts, publishes to MQTT or touches terraform. Secret VALUES are never read: only names and key names.
# Env: NS (default vacuum-cloud), K3S_SH (default tools/k3s.sh of this checkout; set it to another checkout's wrapper when this
# one has no .k3s/kubeconfig), S3_HOST (default: the k3d node IP).
# Each check emits one JSON line {layer,id,control,result,command,evidence}; result is PASS, FAIL, NOT CHECKED, NOT PINNED or KNOWN LIMIT.
# Needs: jq, python3, curl (curl only for the anonymous bucket probes).
set -uo pipefail
REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
K3S="${K3S_SH:-$REPO/tools/k3s.sh}"
NS="${NS:-vacuum-cloud}"
OUT="${1:-$REPO/local-logs/security-report.html}"
RAW="${OUT%.html}.jsonl"
mkdir -p "$(dirname "$OUT")"
: >"$RAW"

emit() {  # layer id control result command evidence
  jq -cn --arg l "$1" --arg i "$2" --arg c "$3" --arg r "$4" --arg m "$5" --arg e "$6" \
    '{layer:$l,id:$i,control:$c,result:$r,command:$m,evidence:$e}' >>"$RAW"
}
verdict() { if [[ -z "$1" ]]; then echo PASS; else echo FAIL; fi; }  # empty offender list = PASS
finish() {
  python3 "$REPO/scripts/security-report.py" "$RAW" "$OUT" || return 1
  jq -r '[.id,.result,.control]|@tsv' "$RAW" | column -t -s$'\t'
  echo "raw results: $RAW"
}

PODS="$("$K3S" get pods -n "$NS" -o json 2>/dev/null)"
SVCS="$("$K3S" get svc -n "$NS" -o json 2>/dev/null)"
if ! jq -e '.items' >/dev/null 2>&1 <<<"$PODS"; then
  emit cluster C0 "Cluster reachable" "NOT CHECKED" "tools/k3s.sh get pods -n $NS" "cluster unreachable; start it with tools/k3s.sh start"
  finish; exit 1
fi
# every container of every pod, init containers included
CONT='.items[] | .metadata.name as $p | .spec.securityContext as $ps | ((.spec.initContainers // []) + .spec.containers)[] | {p:$p, n:.name, c:., ps:$ps}'
NPODS="$(jq '.items|length' <<<"$PODS")"
CMD_PODS="tools/k3s.sh get pods -n $NS -o json"

check_containers() {  # id control jq-condition-true-for-offenders  (variables: .c container, .ps pod securityContext)
  local off n
  off="$(jq -r "$CONT | select($3) | \"\(.p)/\(.n)\"" <<<"$PODS")"
  n="$(jq -r "[$CONT] | length" <<<"$PODS")"
  emit pods "$1" "$2" "$(verdict "$off")" "$CMD_PODS | jq '.items[].spec.containers[].securityContext'" \
    "$n containers in $NPODS pods checked. ${off:+Offenders: $(tr '\n' ' ' <<<"$off")}${off:-No offenders}"
}
check_containers P1 "Runs as non-root (runAsNonRoot=true, runAsUser not 0)" \
  '((.c.securityContext.runAsNonRoot // .ps.runAsNonRoot // false) != true) or ((.c.securityContext.runAsUser // .ps.runAsUser // 1) == 0)'
check_containers P2 "readOnlyRootFilesystem=true" '(.c.securityContext.readOnlyRootFilesystem // false) != true'
check_containers P3 "allowPrivilegeEscalation=false and capabilities drop ALL" \
  '(.c.securityContext.allowPrivilegeEscalation != false) or (((.c.securityContext.capabilities.drop // []) | index("ALL")) == null)'
check_containers P4 "Container is not in privileged mode" '(.c.securityContext.privileged // false) == true'
check_containers P5 "CPU and memory limits set" '((.c.resources.limits.cpu // "") == "") or ((.c.resources.limits.memory // "") == "")'
off="$(jq -r '.items[] | select(.spec.automountServiceAccountToken != false) | .metadata.name' <<<"$PODS")"
emit pods P6 "automountServiceAccountToken=false" "$(verdict "$off")" "$CMD_PODS | jq '.items[].spec.automountServiceAccountToken'" \
  "${off:+Offenders: $(tr '\n' ' ' <<<"$off")}${off:-all $NPODS pods have automountServiceAccountToken=false}"
off="$(jq -r '.items[] | select(.spec.hostNetwork == true or .spec.hostPID == true or .spec.hostIPC == true or ([.spec.volumes[]? | select(.hostPath)] | length > 0)) | .metadata.name' <<<"$PODS")"
emit pods P7 "No hostNetwork, hostPID, hostIPC or hostPath volumes (so no Docker socket)" "$(verdict "$off")" \
  "$CMD_PODS | jq '.items[].spec | hostNetwork, hostPID, hostIPC, volumes[].hostPath'" "${off:+Offenders: $(tr '\n' ' ' <<<"$off")}${off:-none}"

# ---- network exposure
SVC_LINES="$(jq -r '.items[] | "\(.metadata.name) \(.spec.type) \([.spec.ports[]|"\(.port)->\(.nodePort // "-")"]|join(","))"' <<<"$SVCS" | tr '\n' ';')"
np="$(jq -r '.items[] | select(.spec.type=="NodePort") | "\(.metadata.name)=\(.spec.ports[0].port)->\(.spec.ports[0].nodePort)"' <<<"$SVCS" | sort | tr '\n' ' ')"
exp_np="detector-transport=7447->30448 mosquitto-external=1883->31883 policy-store-external=9000->30900 "
if [[ "$np" == "$exp_np" ]]; then res=PASS; else res=FAIL; fi
emit network N1 "Only the expected NodePorts exist: MQTT 31883, S3 30900, Zenoh transport 30448" "$res" "tools/k3s.sh get svc -n $NS" \
  "NodePorts found (service=port->nodePort): ${np:-none}. Expected: $exp_np. Any other NodePort is a FAIL. The Zenoh one is listed again as L8 because it has no authentication."
approval_svc="$(jq -r '.items[] | select(.metadata.name|test("approval")) | .metadata.name' <<<"$SVCS")"
emit network N2 "Approval dashboard has no Service (not exposed)" "$(verdict "$approval_svc")" "tools/k3s.sh get svc -n $NS" \
  "${approval_svc:+Service found: $approval_svc}${approval_svc:-no Service selects the approval pod; it is reached only with kubectl port-forward}"
DEP="$("$K3S" get deploy approval -n "$NS" -o json 2>/dev/null)"
bind="$(jq -r '[.spec.template.spec.containers[0].env[]? | select(.name=="APPROVAL_BIND") | .value] | first // empty' <<<"$DEP")"
hp="$(jq -r '[.spec.template.spec.containers[0].ports[]? | (.hostPort // empty)] | length' <<<"$DEP")"
if [[ -z "$DEP" ]]; then res="NOT CHECKED"; ev="deployment approval not readable"
elif [[ "$bind" == "127.0.0.1" && "$hp" == 0 ]]; then res=PASS; ev="APPROVAL_BIND=$bind, hostPort entries: $hp"
else res=FAIL; ev="APPROVAL_BIND=${bind:-unset}, hostPort entries: $hp"; fi
emit network N3 "Approval binds 127.0.0.1, no hostPort" "$res" "tools/k3s.sh get deploy approval -n $NS -o json | jq 'env APPROVAL_BIND'" "$ev"
exposed="$(jq -r '.items[] | select(.spec.type=="LoadBalancer" or ((.spec.externalIPs // [])|length>0)) | .metadata.name' <<<"$SVCS" | tr '\n' ' ')"
emit network N4 "No LoadBalancer or externalIPs services" "$(verdict "$exposed")" "tools/k3s.sh get svc -n $NS -o json" "${exposed:+Offenders: $exposed}${exposed:-none}"
npol="$("$K3S" get networkpolicy -n "$NS" --no-headers 2>/dev/null | wc -l)"
if [[ "$npol" -gt 0 ]]; then res=PASS; else res=FAIL; fi
emit network N5 "NetworkPolicies restrict pod-to-pod traffic" "$res" "tools/k3s.sh get networkpolicy -n $NS" \
  "$npol NetworkPolicy objects. Without them any pod in the cluster can reach any other. This is not a promise of section 9; shown as a gap."

# ---- secrets (names and key names only; never values)
SEC_NAMES="$("$K3S" get secret -n "$NS" -o json 2>/dev/null | jq -r '.items[] | select(.type=="Opaque") | "\(.metadata.name): keys=[\(.data|keys|join(","))]"')"
if [[ -n "$SEC_NAMES" ]]; then res=PASS; else res=FAIL; fi
emit secrets S1 "Secrets exist (names and key names only)" "$res" \
  "tools/k3s.sh get secret -n $NS -o json | jq '.items[] | name, (.data|keys)'   (values are never read)" "${SEC_NAMES//$'\n'/; }"
plain="$(jq -r '.items[] | .metadata.name as $p | ((.spec.initContainers // []) + .spec.containers)[] | .name as $c | .env[]? | select(.value != null and (.name|test("PASS|SECRET|TOKEN|KEY|CRED";"i"))) | "\($p)/\($c):\(.name)"' <<<"$PODS")"
emit secrets S2 "No credential is a plaintext env value (all via secretKeyRef)" "$(verdict "$plain")" "$CMD_PODS | jq 'env entries named PASS|SECRET|TOKEN|KEY with a literal value'" \
  "${plain:+Plaintext env: $(tr '\n' ' ' <<<"$plain")}${plain:-none (variable names checked, values not printed)}"
cmv="$("$K3S" get configmap -n "$NS" -o json 2>/dev/null | jq -r '.items[] | select(.data != null) | .metadata.name as $n | .data | to_entries[] | select(.value|test("(?i)(password|secret_key|token)\\s*[:=]\\s*[^ $]{4,}")) | "\($n)/\(.key)"')"
ncm="$("$K3S" get configmap -n "$NS" --no-headers 2>/dev/null | wc -l)"
emit secrets S3 "No credential-looking assignment in ConfigMaps" "$(verdict "$cmv")" \
  "tools/k3s.sh get configmap -n $NS -o json | jq 'password/token assignments (ConfigMap and key names only)'" "${cmv:+Suspicious keys: $cmv}${cmv:-none found in $ncm ConfigMaps}"
modes="$(jq -r '.items[] | .metadata.name as $p | .spec.volumes[]? | select(.secret) | "\($p):\(.secret.secretName)=\(.secret.defaultMode // 420)"' <<<"$PODS" | sort -u | tr '\n' ' ')"
bad="$(jq -r '.items[] | .metadata.name as $p | .spec.volumes[]? | select(.secret and ((.secret.defaultMode // 420) > 288)) | "\($p):\(.secret.secretName)"' <<<"$PODS" | sort -u | tr '\n' ' ')"
emit secrets S4 "Secret volumes are not group/world readable (defaultMode <= 0440 = 288)" "$(verdict "$bad")" "$CMD_PODS | jq '.items[].spec.volumes[].secret.defaultMode'" \
  "${bad:+Too open: $bad. }Secret volume modes (decimal; 288=0440): ${modes:-no secret volumes}"
can="$("$K3S" auth can-i get secrets -n "$NS" --as "system:serviceaccount:$NS:default" 2>&1 | head -1)"
case "$can" in no*) res=PASS;; yes*) res=FAIL;; *) res="NOT CHECKED";; esac
emit secrets S5 "Default service account cannot read secrets" "$res" "tools/k3s.sh auth can-i get secrets -n $NS --as system:serviceaccount:$NS:default" "answer: $can"

# ---- MQTT
CM="$("$K3S" get configmap mosquitto-config -n "$NS" -o json 2>/dev/null)"
conf="$(jq -r '.data["mosquitto.conf"] // empty' <<<"$CM")"
anon="$(grep -E '^\s*allow_anonymous' <<<"$conf" | head -1)"
if [[ "$anon" =~ allow_anonymous[[:space:]]+false ]]; then res=PASS; else res=FAIL; fi
emit mqtt M1 "MQTT allow_anonymous false, password file and ACL file configured" "$res" \
  "tools/k3s.sh get configmap mosquitto-config -n $NS -o json | jq '.data[\"mosquitto.conf\"]'" "$(grep -E 'allow_anonymous|password_file|acl_file|listener' <<<"$conf" | tr '\n' ';')"
acl="$(jq -r '.data.acl // empty' <<<"$CM" | grep -vE '^\s*(#|$)')"
res=FAIL
if grep -qxE 'pattern write vacuum/%u/#' <<<"$acl" && ! grep -qE '^\s*(topic|pattern)\s+(readwrite|read)\s+#' <<<"$acl"; then res=PASS; fi
emit mqtt M2 "ACL present: robots write only vacuum/%u/#, no wildcard read" "$res" \
  "tools/k3s.sh get configmap mosquitto-config -n $NS -o json | jq -r .data.acl" "${acl//$'\n'/; }"
emit mqtt M3 "ACL denies another robot's prefix (live publish test)" "NOT CHECKED" "(would need to publish to the broker)" \
  "not probed on purpose: no test messages are published to other robots' prefixes. MQTT 3.1.1 also hides denials (see known limits)."

# ---- buckets (anonymous HTTP GET only)
S3_HOST="${S3_HOST:-$("$K3S" get nodes -o jsonpath='{.items[0].status.addresses[?(@.type=="InternalIP")].address}' 2>/dev/null)}"
S3_PORT="$(jq -r '.items[] | select(.metadata.name=="policy-store-external") | .spec.ports[0].nodePort' <<<"$SVCS")"
pol="$("$K3S" get configmap cloud-init -n "$NS" -o json 2>/dev/null | jq -c '.data["policies-anonymous.json"] // empty | fromjson | .Statement | map({Effect,Action,Resource})')"
res=FAIL
if [[ -z "$pol" ]]; then res="NOT CHECKED"
elif jq -e 'length==1 and .[0].Effect=="Allow" and .[0].Action==["s3:GetObject"] and .[0].Resource==["arn:aws:s3:::policies/approved/*"]' >/dev/null 2>&1 <<<"$pol"; then res=PASS; fi
emit buckets B1 "Bucket policy file: only s3:GetObject on policies/approved/*" "$res" \
  "tools/k3s.sh get configmap cloud-init -n $NS -o json | jq '.data[\"policies-anonymous.json\"]'" "${pol:-not readable}"
probe() {  # id control expected-regex path
  local code
  if [[ -z "$S3_HOST" || -z "$S3_PORT" ]] || ! command -v curl >/dev/null; then
    emit buckets "$1" "$2" "NOT CHECKED" "curl http://<node>:<nodeport>/$4" "no node IP, NodePort or curl available"; return
  fi
  code="$(curl -s -o /dev/null -m 5 -w '%{http_code}' "http://$S3_HOST:$S3_PORT/$4")"
  if [[ "$code" =~ $3 ]]; then res=PASS; else res=FAIL; fi
  emit buckets "$1" "$2" "$res" "curl -s -o /dev/null -w '%{http_code}' http://$S3_HOST:$S3_PORT/$4   (anonymous)" "HTTP $code (expected $3)"
}
probe B2 "Anonymous GET of a private object (policies/candidates/) is 403" '^403$' "policies/candidates/probe.bin"
probe B3 "Anonymous GET in private bucket stuck-raw is 403" '^403$' "stuck-raw/probe.json"
probe B4 "Anonymous LIST of the policies bucket is 403" '^403$' "policies/"
probe B5 "Anonymous GET under policies/approved/ is allowed (200, or 404 when no object exists yet)" '^(200|404)$' "policies/approved/escape_policy.json"

# ---- images
IMGS="$(jq -r "$CONT | .c.image" <<<"$PODS" | sort -u)"
nimg="$(wc -l <<<"$IMGS")"
latest="$(grep -E ':latest$|^[^:@]+$' <<<"$IMGS" | tr '\n' ' ')"
localimg="$(grep -E ':local$' <<<"$IMGS" | tr '\n' ' ')"
pubnodig="$(grep -v '@sha256:' <<<"$IMGS" | grep -vE ':local$' | tr '\n' ' ')"
emit images I1 "No :latest or untagged image" "$(verdict "$latest")" "$CMD_PODS | jq '..image'" "${latest:+Offenders: $latest}${latest:-none of $nimg distinct images}"
emit images I2 "Public images pinned by digest" "$(verdict "$pubnodig")" "$CMD_PODS | jq '..image'" \
  "Public images without digest: ${pubnodig:-none}. With digest: $(grep -c '@sha256:' <<<"$IMGS") of $nimg."
if [[ -z "$localimg" ]]; then res=PASS; else res="NOT PINNED"; fi
pp="$(jq -r "$CONT | select(.c.image|test(\":local\$\")) | .c.imagePullPolicy" <<<"$PODS" | sort -u | tr '\n' ' ')"
emit images I3 "Locally built images (not pinned by digest)" "$res" "$CMD_PODS | jq '..image, ..imagePullPolicy'" \
  "NOT PINNED (local build): ${localimg:-none}. imagePullPolicy of these: ${pp:-n/a}. Built on this host and imported into the node, never pulled."

# ---- known limits (never PASS)
lim() { emit limits "$1" "$2" "KNOWN LIMIT" "docs/demo/cloud-explained.md section 9" "$3"; }
lim L1 "No TLS, password auth only" "MQTT and S3 are plain text on the NodePorts; the Zenoh NodePort has no authentication configured (Q-07 out of scope)."
lim L2 "Shared MinIO root credentials" "Ingestion, trap generator, Jobs and the dashboard use the root credentials of this local cluster."
lim L3 "Frozen bitnamilegacy images" "MinIO builds are pinned and receive no security updates."
lim L4 "Single replica" "Dashboard key and used tokens live in one process; Mosquitto, MinIO, DynamoDB Local and ingestion are single, with no high availability."
lim L5 "Override record is public" "approved/escape_policy.json.override.json is anonymously readable like the rest of approved/."
lim L6 "sha256 binds, it does not authenticate" "Anyone who can write candidates/ could write both weights and eval.json."
lim L8 "Zenoh NodePort without authentication" "Service detector-transport exposes 7447 as NodePort 30448; no authentication is configured in the repository files."
lim L7 "Local cluster only" "No remote apply was ever done; this check says nothing about AWS."

finish
