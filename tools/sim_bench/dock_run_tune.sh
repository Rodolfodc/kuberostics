#!/usr/bin/env bash
# Local-only (Art. V). Tuning of the docking server for a slow simulator, applied to the INSTALLED config inside
# simdock-jazzy only (the repository file belongs to ros-dev). Values in wall seconds; restart the stack afterwards.
#   controller.transform_tolerance                       default 0.1 s, below the odometry TF period seen here (~0.5 s)
#   simple_charging_dock.external_detection_timeout      default 1.0 s
#   controller.use_collision_detection                   default true
# Usage (host): [TF_TOL=1.5] [DETECT_TIMEOUT=5.0] [COLLISION=true] tools/sim_bench/dock_run_tune.sh
set -euo pipefail
docker exec -i -e TF_TOL="${TF_TOL:-1.5}" -e DETECT_TIMEOUT="${DETECT_TIMEOUT:-5.0}" -e COLLISION="${COLLISION:-true}" simdock-jazzy python3 - <<'PY'
import glob, os, yaml
path = glob.glob('/ws/install/vacuum_dock/share/vacuum_dock/config/opennav_docking.yaml')[0]
data = yaml.safe_load(open(path))
p = data['docking_server']['ros__parameters']
p['controller']['transform_tolerance'] = float(os.environ['TF_TOL'])
p['controller']['use_collision_detection'] = os.environ['COLLISION'] == 'true'
p['simple_charging_dock']['external_detection_timeout'] = float(os.environ['DETECT_TIMEOUT'])
yaml.safe_dump(data, open(path, 'w'))
print('controller', p['controller'], '\nexternal_detection_timeout', p['simple_charging_dock']['external_detection_timeout'])
PY
