# .github/

| File | What |
|---|---|
| `workflows/ci.yaml` | colcon build and test on Jazzy and Lyrical; manual fallback only (`workflow_dispatch`). The automatic check is the local CI, `scripts/ci-local.sh` |
| `workflows/cloud.yaml` | validates Terraform and manifests when `docker/detector`, `deploy`, `infra`, cloud scripts or `tools/chaos` change; never builds the detector image |

Specs: 001 (CI matrix), 009a (cloud validation).
