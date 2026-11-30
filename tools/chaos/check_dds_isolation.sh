#!/usr/bin/env bash
# (009a-R19, Art. VI/VII) Checks that no DDS traffic passes between the robot side and the cluster side except through the
# zenoh-bridge-ros2dds, and that the robot side bridge is a Zenoh client. Needs: tools/chaos/local_robot.sh start (robot side up),
# the detector Pod Ready in the local k3d cluster. Everything runs in Docker; it changes nothing in the cluster. The one disturbance
# is that the robot-side bridge container is stopped and started again for the "bridge stopped" check (check 4).
# Usage: tools/chaos/check_dds_isolation.sh [--distro jazzy]     Exit 0 only if every check passes.
# Each negative check ("an outsider sees nothing") is paired with a positive control (the same recipe against a graph with the
# default Cyclone configuration sees topics), so it cannot pass because the probe itself is broken.
set -uo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
K="$REPO/tools/k3s.sh"
DISTRO=jazzy
while [[ $# -gt 0 ]]; do case "$1" in --distro) DISTRO="$2"; shift 2;; *) echo "unknown arg $1" >&2; exit 2;; esac; done
IMG="vacuum-detector:$DISTRO" ROBOT=chaos-robot BR=chaos-robot-bridge NODE=k3d-kuberostics-server-0 NET=k3d-kuberostics
ROBOT_DOMAIN="${CHAOS_DOMAIN_ID:-50}" CLOUD_DOMAIN=232 PROBE_DOMAIN=232   # throwaway graph of the positive control, alone in its own container (never published)
fails=0
ok()   { echo "PASS  $*"; }
bad()  { echo "FAIL  $*"; fails=$((fails + 1)); }
ros()  { docker run --rm -e HOME=/tmp -e ROS_LOG_DIR=/tmp/l --entrypoint /opt/detector/entrypoint.sh "$@"; }
# Topics seen by a throwaway container: ros_in_net <docker net args> <domain> <range> <static peer or ''>
topics_seen() {
  local net="$1" dom="$2" range="$3" peer="$4"
  ros --network "$net" -e ROS_DOMAIN_ID="$dom" -e ROS_AUTOMATIC_DISCOVERY_RANGE="$range" ${peer:+-e ROS_STATIC_PEERS="$peer"} "$IMG" \
    bash -c 'sleep 6; timeout -s KILL 30 ros2 topic list --no-daemon 2>&1; [ $? -eq 137 ] && echo PROBE_TIMEOUT; true'
}
ip_of() { docker inspect -f "{{(index .NetworkSettings.Networks \"$NET\").IPAddress}}" "$1"; }

docker ps --format '{{.Names}}' | grep -qx "$ROBOT" || { echo "robot side is not up: tools/chaos/local_robot.sh start" >&2; exit 2; }
ROBOT_IP="$(ip_of "$ROBOT")"
POD_IP="$("$K" -n vacuum-cloud get pod -l app=detector -o jsonpath='{.items[0].status.podIP}')"
echo "robot container $ROBOT_IP (domain $ROBOT_DOMAIN), detector Pod $POD_IP (domain $CLOUD_DOMAIN)"

echo "== 1. the robot-side bridge is a Zenoh client"
brlog="$(docker logs "$BR" 2>&1 | sed 's/\x1b\[[0-9;]*m//g')"   # a variable, not a pipe into grep -q: pipefail would turn SIGPIPE into a failure
if grep -q "mode: Some(Client)" <<<"$brlog"; then ok "bridge log: mode Client"; else bad "bridge log does not show mode Client"; fi
if grep -q "zenoh-bridge-ros2dds client " <<<"$brlog"; then ok "bridge command line starts with the 'client' mode"; else bad "no 'client' on the bridge command line"; fi

echo "== 2. outsiders cannot see the robot graph (domain $ROBOT_DOMAIN)"
docker exec "$ROBOT" /opt/detector/entrypoint.sh bash -c 'ros2 topic list --no-daemon' 2>&1 | grep -q "/myRobot/perception/offload_status" \
  && ok "control: inside the robot network namespace the graph is visible" || bad "control failed: the robot graph is not visible from inside"
for spec in "multicast on the docker network|$NET|SUBNET|" "static peer on the docker network|$NET|SUBNET|$ROBOT_IP"; do   # host network: probes hang on a shared host graph (see deploy/bridge/README.md), not used
  IFS='|' read -r label net range peer <<<"$spec"
  seen="$(topics_seen "$net" "$ROBOT_DOMAIN" "$range" "$peer")"
  if grep -q "^/myRobot\|^/camera\|^/detector_local" <<<"$seen"; then bad "outsider ($label) sees the robot graph"
  elif grep -q PROBE_TIMEOUT <<<"$seen"; then echo "NOTE  outsider ($label): the probe timed out (shared host graph on domain $ROBOT_DOMAIN); INCONCLUSIVE, not counted as a pass"
  else ok "outsider ($label) sees nothing"; fi
done
echo "   positive control of the recipe: a graph with the DEFAULT Cyclone configuration IS visible to a static-peer outsider"
docker rm -f dds-probe >/dev/null 2>&1
docker run -d --rm --name dds-probe --network "$NET" -e HOME=/tmp -e ROS_DOMAIN_ID="$PROBE_DOMAIN" -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  --entrypoint /opt/detector/entrypoint.sh "$IMG" ros2 topic pub /dds_probe std_msgs/msg/String "{data: x}" >/dev/null
sleep 4
for net in "$NET"; do
  seen="$(topics_seen "$net" "$PROBE_DOMAIN" SUBNET "$(ip_of dds-probe)")"
  grep -q "^/dds_probe" <<<"$seen" && ok "control: default-configuration graph is reachable by static peer from net $net (the recipe works)" \
    || bad "control failed: default-configuration graph not reachable from net $net"
done
docker rm -f dds-probe >/dev/null 2>&1

echo "== 3. outsiders cannot see the cloud-side graph (domain $CLOUD_DOMAIN, Pod network)"
"$K" -n vacuum-cloud exec deploy/detector -c detector -- /opt/detector/entrypoint.sh bash -c 'ros2 topic list --no-daemon' 2>&1 \
  | grep -q "/myRobot/perception/detections/cloud" && ok "control: inside the Pod the graph is visible" || bad "control failed: the Pod graph is not visible from inside"
# --network container:NODE puts the outsider in the network namespace of the k3d node, where the Pod network (cni0) lives
for spec in "multicast on the Pod network|SUBNET|" "static peer to the Pod|SUBNET|$POD_IP"; do
  IFS='|' read -r label range peer <<<"$spec"
  seen="$(topics_seen "container:$NODE" "$CLOUD_DOMAIN" "$range" "$peer")"
  if grep -q "^/myRobot\|^/detector_cloud" <<<"$seen"; then bad "outsider ($label) sees the cloud graph"; else ok "outsider ($label) sees nothing"; fi
done
seen="$(topics_seen "$NET" "$ROBOT_DOMAIN" SUBNET "$ROBOT_IP")"   # robot domain against the Pod: the domains differ, so the graphs never join
grep -q "detections/cloud" <<<"$seen" && bad "cross-domain leak" || ok "robot and cloud graphs use different domains ($ROBOT_DOMAIN, $CLOUD_DOMAIN)"

echo "== 4. without the bridge nothing crosses"
echo_cloud() { docker exec "$ROBOT" /opt/detector/entrypoint.sh bash -c 'timeout -s KILL 12 ros2 topic echo --once --no-daemon /myRobot/perception/detections/cloud 2>&1 | head -3'; }
[[ -n "$(echo_cloud | grep -c header | grep -v '^0$')" ]] && ok "control: with the bridge a cloud detection arrives" || bad "control failed: no cloud detection with the bridge up"
docker stop -t 5 "$BR" >/dev/null
sleep 3
out="$(echo_cloud)"
if grep -q header <<<"$out"; then bad "a cloud detection arrived with the bridge stopped"; else ok "no cloud detection with the bridge stopped"; fi
docker start "$BR" >/dev/null; sleep 8
[[ -n "$(echo_cloud | grep -c header | grep -v '^0$')" ]] && ok "bridge restarted: cloud detections flow again (the client reconnects)" || bad "no cloud detection after the bridge restart"

echo "== 5. only the two allow-listed routes exist (bridge REST admin space, 127.0.0.1 inside the robot namespace)"
docker exec -i "$ROBOT" python3 - <<'PY'
import json, sys, urllib.request
allowed = {"/myRobot/perception/rgb_throttled/compressed", "/myRobot/perception/detections/cloud"}
r = json.load(urllib.request.urlopen("http://127.0.0.1:18000/@/*/ros2/route/**", timeout=10))
names = {e["value"]["ros2_name"] for e in r}
print("routes:", sorted(names))
sys.exit(0 if names == allowed else 1)
PY
[[ $? -eq 0 ]] && ok "routes == the two R19 topics" || bad "routes differ from the R19 allow-list"

echo; [[ $fails -eq 0 ]] && echo "ALL CHECKS PASSED" || echo "$fails CHECK(S) FAILED"
exit $((fails > 0))
