#!/usr/bin/env bash
# kubectl pinned to the local k3d cluster "kuberostics". Never touches the user's own kubeconfig.
# Usage: tools/k3s.sh up | start | stop | down | <kubectl args...>
#   up    create the cluster, or start it when it exists but is stopped; refresh the kubeconfig
#   start start an existing stopped cluster (keeps its images and data)   stop  stop it without deleting anything
#   import <img>... | has-image <ref> | pull-image <ref>: images inside the node
#   down  DELETE the cluster (asks for confirmation upstream)
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
NAME="kuberostics"
export KUBECONFIG="$REPO/.k3s/kubeconfig"
mkdir -p "$REPO/.k3s"

need() { command -v "$1" >/dev/null 2>&1 || { echo "$1 is not installed (needed for the local K3s cluster)" >&2; exit 127; }; }

case "${1:-}" in
  up)   need k3d
        if k3d cluster list "$NAME" >/dev/null 2>&1; then k3d cluster start "$NAME"
        else k3d cluster create "$NAME" --kubeconfig-update-default=false --kubeconfig-switch-context=false; fi
        k3d kubeconfig get "$NAME" >"$KUBECONFIG"; chmod 600 "$KUBECONFIG";;
  start) need k3d; k3d cluster start "$NAME"; k3d kubeconfig get "$NAME" >"$KUBECONFIG"; chmod 600 "$KUBECONFIG";;
  stop) need k3d; k3d cluster stop "$NAME";;
  # Images of the node (containerd) of THIS cluster only. import: local image -> node, with a ctr fallback when
  # `k3d image import` fails (seen with eclipse-mosquitto). has-image / pull-image: a ref as the Pod spec writes it
  # (digest included); pull-image needs the network, so run it before an offline demo.
  import) need k3d; shift
        for img in "$@"; do
          k3d image import -c "$NAME" "$img" || docker save "$img" | docker exec -i "k3d-$NAME-server-0" ctr -n k8s.io images import -
        done;;
  has-image)  docker exec "k3d-$NAME-server-0" crictl inspecti "${2:?image ref}" >/dev/null 2>&1;;
  pull-image) docker exec "k3d-$NAME-server-0" crictl pull "${2:?image ref}";;
  down) need k3d; k3d cluster delete "$NAME"; rm -f "$KUBECONFIG";;
  "")   echo "usage: $0 up|start|stop|down|import|has-image|pull-image|<kubectl args>" >&2; exit 2;;
  *)    need kubectl
        [[ -f "$KUBECONFIG" ]] || { echo "cluster not created; run: tools/k3s.sh up" >&2; exit 1; }
        exec kubectl --context "k3d-$NAME" "$@";;
esac
