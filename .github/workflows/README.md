# .github/

| File | What |
|---|---|
| `workflows/ci.yaml` | colcon build and test on Jazzy and Lyrical; manual fallback only (`workflow_dispatch`). The automatic check is the local CI, `scripts/ci-local.sh` |
| `workflows/cloud.yaml` | validates Terraform and manifests when `docker/detector`, `deploy`, `infra`, cloud scripts or `tools/chaos` change; never builds the detector image |

Specs: 001 (CI matrix), 009a (cloud validation).

## Related

| What | Where |
|---|---|
| Local CI that replaces the automatic run | `scripts/ci-local.sh`, `scripts/ci-local-all.sh` ([scripts](../../scripts/README.md)) |
| What `cloud.yaml` validates | [`deploy/`](../../deploy/README.md), [`infra/`](../../infra/README.md), `scripts/check-cloud.sh` |

Gotcha: `ci.yaml` runs only on `workflow_dispatch`; a green GitHub check is not expected on PRs, the status `ci/local` is published by the local script.
