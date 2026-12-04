#!/usr/bin/env bash
# Local-only (Art. V). ONE-COMMAND proof of the cloud + learned-escape loop with the REAL robot stack in the CoppeliaSim House scene:
#   real stuck (box on the floor) -> real stuck_detector -> escape -> real cloud_sync spools the StuckEvent -> low battery -> dock ->
#   CHARGED -> SyncGate runs the attempt, MQTT PUBACK -> ingestion (DynamoDB + MinIO) on the local k3d cluster -> trap generator ->
#   training Job -> twin Job (008-R23 evaluation) -> approval -> weights released to the robot -> cloud_sync downloads (ETag, sidecar
#   sha256) -> PolicyHolder loads only in CHARGED -> the next real stuck is served by PolicyEscapeSession (scripted fallback).
# It builds on demo-sim.sh (mission stack: simulator via tools/sim.sh, container, scene events) and on the cluster that
# `demo/demo-k8s.sh up` (or tools/k3s.sh up + tools/tf.sh) created; it never creates, deletes or applies anything on the cluster
# except Jobs it names itself. No teleop, no injected StuckEvent, no third-party file edited, no editor setting changed.
#
#   cloud-demo-sim.sh auto            everything below in order, then the verdict (about 1 h 15 min wall)
#   cloud-demo-sim.sh preflight       cluster up, broker and store reachable, simulator not running (or ours), secrets present
#   cloud-demo-sim.sh up              simulator + scene + container (demo-sim.sh up, ~10 min the first time: it builds the container)
#   cloud-demo-sim.sh leg1            stack with cloud_sync + policy strategy, operator start, box event, wait for CHARGED after the dock
#   cloud-demo-sim.sh ingest          wait for the event in the cloud (MinIO object + DynamoDB item), print the evidence
#   cloud-demo-sim.sh train           trap generator Job, training Job, twin Job (no synthetic events), eval.json
#   cloud-demo-sim.sh approve         the human step done through the approval page API (see APPROVE below), then release the weights
#   cloud-demo-sim.sh leg2            wait for download + 'policy weights loaded' in CHARGED, operator start, box event, escape by policy
#   cloud-demo-sim.sh verdict         timeline.csv + verdict table of the last run
#   cloud-demo-sim.sh stop            container + simulator started by tools/sim.sh (own PID only); the cluster is left as it is
# Env: RUN (default cloud1), CLOUD_SECRETS (folder with env and robot-pw; default demo/k8s-rehearsal/.secrets next to the repo),
#      K3S (default tools/k3s.sh of this tree), TRAIN_ARGS, TRAIN_CPU (default 4), APPROVE_MODE (auto|override|manual; default auto:
#      plain approval when eval.json passed, else the recorded override with a reason, as in the k8s rehearsal),
#      MISSION_CONTAINER (default cloudsim-jazzy), DOMAIN (default 94), RUN_TIMEOUT.
# What is autonomous, what is a bench setting, what is a human step: see CLOUD_SIM_VALIDATION.md next to this file.
set -euo pipefail
B="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"; R="$(cd "$B/../.." && pwd)"; OUT="$R/.sim/mission-run"
export PYTHONDONTWRITEBYTECODE=1
export MISSION_CONTAINER="${MISSION_CONTAINER:-cloudsim-jazzy}" DOMAIN="${DOMAIN:-94}"
# bench settings, logged in cloud_events.csv: RESUME=0 keeps the robot CHARGED after the battery dock (see mission_stack.sh), SCENE_ARGS
# is empty by default (the low box); --trap would place the U-shaped trap of 3 tall boxes the laser sees, which makes coverage FAIL (skip ratio) and send the robot to the dock instead of getting it stuck (see CLOUD_SIM_VALIDATION.md)
export RESUME="${RESUME:-0}" SCENE_ARGS="${SCENE_ARGS-}"
RUN="${RUN:-cloud1}"; export RUN; L="$OUT/logs_$RUN"; C="$MISSION_CONTAINER"
SECRETS="${CLOUD_SECRETS:-$(cd "$R/.." && pwd)/demo/k8s-rehearsal/.secrets}"
K3S="${K3S:-$R/tools/k3s.sh}"; NS=vacuum-cloud; NODE=k3d-kuberostics-server-0; NETWORK=k3d-kuberostics
MQTT_PORT=31883; S3_PORT=30900; PF_PORT="${PF_PORT:-18081}"
TRAIN_ARGS="${TRAIN_ARGS:---timesteps 2000 --generations 1 --workers 4 --val-episodes 100 --max-minutes 10}"
TRAIN_CPU="${TRAIN_CPU:-4}"
HELPER_IMAGE=vacuum-cloud-ingestion:local
POLICY_C=/out/logs_$RUN/policy/escape_policy.json      # path inside the container, shared by cloud_sync and escape_server
POLICY_H=$L/policy/escape_policy.json
EV="$L/cloud_events.csv"                                # wall epoch, event, detail (written by this script only)
k() { "$K3S" -n "$NS" "$@"; }
now() { date +%s.%N; }
ev() { mkdir -p "$L"; echo "$(now),$1,$2" >>"$L/cloud_events.csv"; echo "[$(date +%T)] $1 $2"; }
die() { echo "FAIL: $*" >&2; exit 1; }
node_ip() { docker inspect "k3d-kuberostics-server-0" --format '{{(index .NetworkSettings.Networks "k3d-kuberostics").IPAddress}}'; }
load_secrets() { [ -f "$SECRETS/env" ] && [ -f "$SECRETS/robot-pw" ] || die "no secrets in $SECRETS (demo-k8s.sh up creates them; never commit them)"; . "$SECRETS/env"; }
cslog() { [ -s "$1/cloud_sync.log" ] && echo "$1/cloud_sync.log" || echo "$1/skeleton.log"; }   # standalone workaround or the skeleton log (cloud:=true)
cx() { "$B/mission_dx.sh" "$@"; }
s3py() {   # python on stdin against MinIO (root credentials of this local cluster), args passed through
  docker run -i --rm --network "$NETWORK" --cpus=1 --user "$(id -u):$(id -g)" -e HOME=/tmp -e PYTHONDONTWRITEBYTECODE=1 \
    -e S3="http://$NODE:$S3_PORT" -e AK="$MINIO_USER" -e SK="$MINIO_PASS" -v "$L":/logs --entrypoint python3 "$HELPER_IMAGE" - "$@"
}
S3HEAD='import os,sys,json,boto3
s3=boto3.resource("s3",endpoint_url=os.environ["S3"],aws_access_key_id=os.environ["AK"],aws_secret_access_key=os.environ["SK"],region_name="us-east-1")
def get(b,k): return s3.Object(b,k).get()["Body"].read()'

preflight() {
  load_secrets
  [ -x "$K3S" ] || die "no $K3S"
  "$K3S" get nodes >/dev/null 2>&1 || "$K3S" start >/dev/null 2>&1 || die "cluster kuberostics not reachable (tools/k3s.sh up, or demo/demo-k8s.sh up)"
  local d; for d in mosquitto policy-store dynamodb ingestion approval; do
    [ "$(k get deploy "$d" -o jsonpath='{.status.readyReplicas}' 2>/dev/null)" = 1 ] || die "deployment $d not ready: run demo/demo-k8s.sh up"; done
  local ip; ip=$(node_ip)
  timeout 5 bash -c "</dev/tcp/$ip/$MQTT_PORT" || die "MQTT $ip:$MQTT_PORT not reachable from the host"
  timeout 5 bash -c "</dev/tcp/$ip/$S3_PORT" || die "policy store $ip:$S3_PORT not reachable"
  mkdir -p "$L"
  { echo "mqtt endpoint:  $ip:$MQTT_PORT (NodePort of the k3d node, reachable from host-network containers; user robot1)"
    echo "policy store:   http://$ip:$S3_PORT/policies/approved/escape_policy.json (anonymous read of approved/ only)"
    echo "simulator:      $("$R/tools/sim.sh" status 2>&1 | head -1)"; } >"$L/preflight.txt" 2>&1 || true
  s3py >"$L/approved_before.txt" <<PY
$S3HEAD
for o in s3.Bucket("policies").objects.filter(Prefix="approved/"):
    print(o.key, o.size, o.e_tag)
PY
  cat "$L/preflight.txt"; echo "approved/ before this run:"; sed 's/^/   /' "$L/approved_before.txt"
  ev preflight "cluster up, broker $ip:$MQTT_PORT, store $ip:$S3_PORT, approved before: $(wc -l <"$L/approved_before.txt") object(s)"
}

up() { RUN="$RUN" "$B/demo-sim.sh" up; }

write_params() {   # NO password in the file: only the path of the password file inside the container
  local ip url="$1"; ip=$(node_ip)
  mkdir -p "$L/spool" "$L/policy"; chmod 777 "$L" "$L/spool" "$L/policy"
  cat >"$L/cloud_sync.yaml" <<EOF
cloud_sync:
  ros__parameters:
    robot_id: robot1
    mqtt_host: "$ip"
    mqtt_port: $MQTT_PORT
    mqtt_username: robot1
    mqtt_password_file: /run/robot-pw
    weights_url: "$url"
    spool_dir: /out/logs_$RUN/spool
    sync_period_s: 20.0
EOF
  docker cp "$SECRETS/robot-pw" "$C:/run/robot-pw"
}

leg1() {
  load_secrets
  local ip; ip=$(node_ip)
  # bench setting: the weights URL points at a key that does not exist yet. approved/ of this cluster still holds the weights of the
  # earlier rehearsal and the robot boots CHARGED, so with the real URL it would load THOSE at boot and serve stuck #1 with them.
  # The real URL is set (ros2 param set) only after the approval, see release.
  write_params "http://$ip:$S3_PORT/policies/approved/not_released_yet.json"
  : >"$EV"; ev bench_step "RESUME=$RESUME (resume_command none: the robot stays CHARGED after the battery dock); SCENE_ARGS='$SCENE_ARGS'; weights_url withheld until the approval; cloud_sync started by the skeleton (cloud:=true; CLOUD_STANDALONE=${CLOUD_STANDALONE:-0}); sync_period_s 20"
  ev leg1_start "stack with cloud:=true strategy:=policy policy_path=$POLICY_C"
  CLOUD=1 STRATEGY=policy POLICY_PATH="$POLICY_C" RUN="$RUN" "$B/demo-sim.sh" stack
  grep -E "cloud_sync.*(configured|activated|rror)" "$(cslog "$L")" | head -5 || true
  grep -q "\[cloud_sync\].*activated" "$(cslog "$L")" || die "cloud_sync did not reach active (see $(cslog "$L"))"
  ev cloud_sync_active "lifecycle_manager_optional activated cloud_sync"
  CLOUD=1 STRATEGY=policy RUN="$RUN" "$B/demo-sim.sh" run
}

ingest() {   # ingest [cloud_sync.log] [evidence file name] [event name]: the events that log says were spooled must be in the cloud
  load_secrets
  local logf="${1:-$(cslog "$L")}" outf="${2:-cloud_ingest_evidence.txt}" evn="${3:-ingested}"
  local id; id=$(grep -ho "stuck event [0-9a-f]\{8\} spooled" "$logf" | awk '{print $3}' | sort -u | tr '\n' ' ')
  [ -n "$id" ] || die "no 'stuck event ... spooled' line in cloud_sync.log: no real StuckEvent reached cloud_sync"
  echo "event ids spooled by the robot: $id"
  local i n=0
  for i in $(seq 60); do
    n=$(s3py $id <<PY
$S3HEAD
print(sum(1 for p in sys.argv[1:] for _ in s3.Bucket("stuck-raw").objects.filter(Prefix="robot1/"+p)))
PY
)
    [ "$n" -ge "$(echo $id | wc -w)" ] && break; sleep 2
  done
  [ "$n" -ge 1 ] || die "ingestion has not stored the robot's event(s)"
  ev "$evn" "$n object(s) in stuck-raw for event ids $id"
  s3py $id >"$L/$outf" <<PY
$S3HEAD
for p in sys.argv[1:]:
    for o in s3.Bucket("stuck-raw").objects.filter(Prefix="robot1/"+p):
        d=json.loads(get("stuck-raw",o.key))
        print("MinIO stuck-raw/%s  %d bytes  modified %s  cause=%s beams=%d robot=%s stamp=%s" % (o.key,o.size,o.last_modified,d.get("cause"),len(d["scan"]["ranges"]),d.get("robot"),d.get("stamp")))
    if [t for t in s3.Bucket("traps").objects.filter(Prefix="stuck/stuck_"+d["event_id"])]: print("trap generated from this event: traps/stuck/stuck_%s.json" % d["event_id"])
print("stuck-rejected objects:", sum(1 for _ in s3.Bucket("stuck-rejected").objects.all()))
PY
  k exec deploy/ingestion -- python3 -c "
import os,boto3,sys
t=boto3.resource('dynamodb',endpoint_url=os.environ['DYNAMODB_ENDPOINT'],region_name='us-east-1').Table('stuck_events')
for it in t.scan()['Items']:
    if any(it['event_id'].startswith(p) for p in sys.argv[1:]): print('DynamoDB stuck_events', {k:str(v) for k,v in it.items()})
" $id >>"$L/$outf" 2>&1 || echo "(DynamoDB peek failed)" >>"$L/$outf"
  k logs deploy/ingestion --tail=200 | grep -E "handled" | tail -5 | sed 's/^/ingestion log| /' >>"$L/$outf" || true
  cat "$L/$outf"
  grep -q "DynamoDB" "$L/$outf" && ev "${evn}_dynamodb"  "stuck_events item for the robot's event" || echo "warning: no DynamoDB item found"
  grep -E "sync attempt|events_sent|PUBACK" "$(cslog "$L")" | grep cloud_sync | head -6
}

wait_job() {
  local job=$1 limit=$2 t0 st; t0=$(date +%s)
  while true; do
    st=$(k get job "$job" -o jsonpath='{.status.succeeded}/{.status.failed}' 2>/dev/null || echo "?/?")
    case "$st" in 1/*) echo "job $job complete in $(( $(date +%s) - t0 )) s"; return 0;; esac
    case "$st" in */[1-9]*) k logs "job/$job" --tail=30 >&2 || true; die "job $job failed";; esac
    [ $(( $(date +%s) - t0 )) -lt "$limit" ] || die "job $job exceeded $limit s"
    sleep 5
  done
}

train() {
  load_secrets
  local run tg tjob wjob; run="sim-$(date +%m%d-%H%M%S)"; printf '%s' "$run" >"$L/cloud_run_id"
  ev cloud_cycle_start "run $run (traps = all of stuck-raw: the robot's real event(s) plus the earlier rehearsal's synthetic ones)"
  tg="trap-generator-$run"; tg=${tg:0:50}
  k create job --from=cronjob/trap-generator "$tg" >/dev/null; wait_job "$tg" 180; ev traps_done "$tg"
  tjob=$(JOB_CPU_LIMIT=$TRAIN_CPU "$R/scripts/render-job.sh" training "$run" python3 /repo/rl/scripts/train_job.py $TRAIN_ARGS | tee "$L/training-job.json" | jq -r .metadata.name)
  k create -f "$L/training-job.json" >/dev/null; ev training_start "$tjob ($TRAIN_ARGS)"; wait_job "$tjob" 1800
  k logs "job/$tjob" --tail=6 | cut -c1-260 | sed 's/^/training| /' | tee "$L/cloud_training_tail.txt"; ev training_done "$tjob"
  wjob=$("$R/scripts/render-job.sh" twin "$run" | tee "$L/twin-job.json" | jq -r .metadata.name)
  k create -f "$L/twin-job.json" >/dev/null; ev twin_start "$wjob (008-R23 evaluation on held-out traps)"; wait_job "$wjob" 900
  k logs "job/$wjob" --tail=15 | cut -c1-300 | sed 's/^/twin| /' >"$L/cloud_twin_tail.txt" || true
  s3py "$run" >"$L/cloud_candidate_eval.txt" <<PY
$S3HEAD
run=sys.argv[1]
ev=json.loads(get("policies",f"candidates/{run}/eval.json"))
sha=get("policies",f"candidates/{run}/escape_policy.json.sha256").decode().split()[0]
json.dump(ev,open("/logs/cloud_eval.json","w"),indent=1)
print("eval.json pass=%s sha256=%s" % (ev.get("pass"), ev.get("sha256")))
print("eval sha256 == weights sidecar sha256:", ev.get("sha256")==sha)
print("reasons:", "; ".join(ev.get("reasons",[])) or "-")
print({k:v for k,v in ev.items() if isinstance(v,(int,float,bool,str)) and k not in ("sha256",)})
PY
  cat "$L/cloud_candidate_eval.txt"; ev twin_done "$wjob; $(head -1 "$L/cloud_candidate_eval.txt")"
}

approve() {
  # APPROVE: the human step. The approval page is not exposed; the same HTTP API the page's buttons call is used here with the
  # approver credentials from the secrets file, through kubectl port-forward on 127.0.0.1: GET / for the form token bound to
  # (run id, weights sha256, eval sha256), POST /approve (or /override with a reason when the 008-R23 criterion failed).
  load_secrets
  local run url="http://127.0.0.1:$PF_PORT" auth page token code path=/approve extra=() pf
  run=$(cat "$L/cloud_run_id"); auth="$APPROVAL_USER:$APPROVAL_PASS"
  if [ "${APPROVE_MODE:-auto}" = manual ]; then
    echo "open $url (port-forward started below) user $APPROVAL_USER, password in $SECRETS/env key APPROVAL_PASS; approve run $run"
  fi
  k port-forward deployment/approval "$PF_PORT:8080" >"$L/port-forward.log" 2>&1 &
  pf=$!; trap 'kill '"$pf"' 2>/dev/null || true' RETURN
  for _ in $(seq 30); do curl -s -o /dev/null "$url/" && break; sleep 1; done
  if [ "${APPROVE_MODE:-auto}" = manual ]; then
    read -r -p "press enter after you clicked Approve for $run " _
  else
    page=$(curl -s -u "$auth" "$url/")
    token=$(python3 -I -c '
import re,sys,html
run=sys.argv[1]; text=sys.stdin.read()
for sec in re.findall(r"<section>(.*?)</section>", text, re.S):
    if f"<h2>{html.escape(run)}</h2>" in sec:
        m=re.search(r"name=.token. value=.([0-9a-f]+).", sec); print(m.group(1) if m else "")
' "$run" <<<"$page")
    if [ -z "$token" ]; then
      [ "${APPROVE_MODE:-auto}" != strict ] || die "candidate failed the criterion and APPROVE_MODE=strict"
      path=/override
      page=$(curl -s -u "$auth" "$url/override?run_id=$run")
      token=$(grep -o 'name="token" value="[0-9a-f]*"' <<<"$page" | head -1 | sed 's/.*value="//; s/"$//')
      [ -n "$token" ] || die "no override form for $run"
      extra=(--data-urlencode "action=override" --data-urlencode "reason=bench: learned policy below the 008-R23 criterion accepted to exercise the provisioning chain (fetch, load in CHARGED, actuation); no performance claim")
      ev human_step "APPROVAL BY OVERRIDE through the approval API (a person would click this): the candidate did NOT pass 008-R23 ($(jq -r '.reasons|join(\"; \")' "$L/cloud_eval.json" 2>/dev/null)); reason recorded next to the weights: bench: learned policy below the 008-R23 criterion accepted to exercise the provisioning chain (fetch, load in CHARGED, actuation); no performance claim"; ev approval_mode "OVERRIDE"
    else
      ev approval_mode "PLAIN approval (candidate passed 008-R23)"
    fi
    code=$(curl -s -o /dev/null -w '%{http_code}' -u "$auth" --data-urlencode "run_id=$run" --data-urlencode "token=$token" "${extra[@]}" "$url$path")
    [ "$code" = 200 ] || die "approval POST gave HTTP $code"
  fi
  s3py "$run" >"$L/cloud_approved_evidence.txt" <<PY
$S3HEAD
import hashlib
run=sys.argv[1]
w=get("policies","approved/escape_policy.json"); side=get("policies","approved/escape_policy.json.sha256").decode().split()[0]
ev=json.loads(get("policies",f"candidates/{run}/eval.json")); h=hashlib.sha256(w).hexdigest()
print("approved/ sha256 %s sidecar %s eval.json %s" % (h, "match" if side==h else "MISMATCH", "match" if ev["sha256"]==h else "MISMATCH"))
open("/logs/cloud_approved_sha","w").write(h)
PY
  cat "$L/cloud_approved_evidence.txt"; grep -q MISMATCH "$L/cloud_approved_evidence.txt" && die "sha mismatch after approval"
  ev approved "$(head -c 200 "$L/cloud_approved_evidence.txt" | tr -d '\n')"
}

release() {   # bench setting, see leg1: point the running cloud_sync at the real approved/ URL
  local ip; ip=$(node_ip)
  local i   # the first ros2 CLI call after a quiet period can answer "Node not found" (cold daemon): retry
  for i in 1 2 3 4 5 6; do
    cx ros2 param set /cloud_sync weights_url "http://$ip:$S3_PORT/policies/approved/escape_policy.json" 2>&1 | tee -a "$L/release.log" | grep -q "Set parameter successful" && break
    sleep 3
  done
  cx ros2 param get /cloud_sync weights_url | tee -a "$L/release.log" | grep -q "approved/escape_policy.json" || die "weights_url was not set on cloud_sync"
  ev weights_released "bench setting: ros2 param set /cloud_sync weights_url -> approved/ (the robot is CHARGED; the next attempt fetches)"
}

leg2() {
  # LEG2=restart (default): the person restarts the robot ON THE DOCK (stack RUNb; weights and spool live on the robot disk under
  #   /out/logs_$RUN, so the boot in CHARGED reloads them). Reason: after a long idle time on the dock (cloud training takes 10 min)
  #   the simulated robot creeps away from the dock pose and the next undock fails with "Collision detected" (see CLOUD_SIM_VALIDATION.md).
  # LEG2=inplace: same stack, weights downloaded and loaded while CHARGED; the robot is first put back on the dock pose through the
  #   Remote API (environment action) before the operator start.
  load_secrets
  local sha mode="${LEG2:-restart}" L1="$L" L2 sp
  sha=$(cut -c1-12 "$L/cloud_approved_sha")
  if [ "$mode" = restart ]; then
    L2="${L}${LEG2_SUFFIX:-b}"
    ( RUN="${RUN}${LEG2_SUFFIX:-b}"; L="$L2"; mkdir -p "$L"; : >"$L/cloud_events.csv"
      ev bench_step "stack restarted ON THE DOCK before leg 2 (D-B: a robot idle on the dock creeps away and the next undock fails); weights and spool stay on the robot disk"
      write_params "http://$(node_ip):$S3_PORT/policies/approved/escape_policy.json"
      ev leg2_start "stack restarted on the dock with the approved weights on the robot disk: cloud:=true strategy:=policy"
      CLOUD=1 STRATEGY=policy POLICY_PATH="$POLICY_C" RUN="$RUN" "$B/demo-sim.sh" stack )
  else
    L2="$L"; release; put_on_dock
  fi
  echo "waiting for 'policy weights loaded: sha256 $sha' while the robot is CHARGED"
  timeout "${LOAD_TIMEOUT:-300}" bash -c "until grep -q 'policy weights loaded: sha256 $sha' '$L2/skeleton.log'; do sleep 3; done" \
    || die "the approved weights ($sha) were not loaded (see $L2/skeleton.log: cloud_sync and escape_server lines)"
  ( L="$L2"; ev policy_loaded "$(grep 'policy weights loaded' "$L2/skeleton.log" | tail -1 | sed 's/.*\]: //')" )
  sleep 2
  python3 "$B/mission_scene_events.py" "$L2" ${BOX_ARGS:-} >"$L2/scene_events2.log" 2>&1 &
  sp=$!
  ( L="$L2"; ev operator_start "operator start (the same single button as leg 1); the box event runs again" )
  cx python3 /repo/tools/sim_bench/dock_live_ctl.py start
  # the first escape after the start is the POCKET_EXIT one (not a policy goal); wait for the policy phase to end, then its result
  timeout "${RUN_TIMEOUT:-1500}" bash -c "until grep -qE 'policy phase (done|abandoned)' '$L2/skeleton.log'; do sleep 3; done" \
    && { sleep 25; echo "policy-served escape ended"; } || echo "timeout: no policy-served escape within the limit"
  # the policy-served stuck event was spooled; the robot goes on cleaning, docks on low battery and, in CHARGED, uploads it
  echo "waiting for the next dock and CHARGED (the upload of the leg-2 events)"
  timeout "${DOCK_TIMEOUT:-2400}" bash -c "until awk -F, '\$3==\"notification\" && \$4==\"DOCKED\"{l=NR} \$3==\"ia368ii_mode\" && \$4==\"CHARGED\" && l && NR>l{f=1} END{exit !f}' '$L2/timeline.csv'; do sleep 5; done" \
    && ( L="$L2"; ev leg2_charged "second CHARGED after the policy-served stuck" ) || echo "timeout: no second CHARGED"
  kill "$sp" 2>/dev/null || true
  python3 "$B/mission_scene_events.py" "$L2" --check-clean | tee -a "$L2/scene_events2.log" || echo "WARNING: boxes left in the scene"
  ( L="$L2"; ingest "$(cslog "$L2")" cloud_ingest_evidence_leg2.txt ingested_leg2 ) || echo "leg-2 events not found in the cloud"
  sleep 3
  verdict
}

put_on_dock() {   # environment action through the Remote API: the robot is put back on the charging base pose (as mission_restart.sh does)
  timeout 60 python3 "$B/dock_run_sim.py" teleport 4.10 5.216 --heading 90
  sleep 5
}

verdict() { python3 "$B/cloud_demo_verdict.py" "$L" $(ls -d "${L}"[b-z] 2>/dev/null); }   # the run and its restarted stacks (RUNb, RUNc, ...)

case "${1:-}" in
  auto)      preflight; up; leg1; ingest; train; approve; leg2 ;;   # ONE unattended pass: nothing is typed between the steps
  preflight) preflight ;;
  up)        up ;;
  leg1)      leg1 ;;
  ingest)    ingest ;;
  train)     train ;;
  approve)   approve ;;
  release)   release ;;
  leg2)      leg2 ;;
  verdict)   verdict ;;
  stop)      "$B/demo-sim.sh" stop ;;
  *) sed -n 2,26p "$0"; exit 2 ;;
esac
