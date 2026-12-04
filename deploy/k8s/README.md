# deploy/k8s/

Kubernetes manifests as `*.yaml.tpl` templates. They are rendered by the Terraform module `infra/modules/workloads`
(`templatefile`) and by the scripts, from the same source, so `kubeconform` and `apply` see the same objects. The namespace is
`vacuum-cloud`. Credentials come from Secrets created out of band; none is in a template.

## Resources

| Template | Objects (from the file) | Rendered by | Notes |
|---|---|---|---|
| `detector.yaml.tpl` | ConfigMaps `detector-config`, `bridge-cloud`; PVC `detector-weights`; Deployment `detector`; Service `detector-transport` | Terraform, `scripts/render-detector-local.sh` | `livenessProbe` only, DDS domain 232, image never pulled |
| `cloud-sync.yaml.tpl` | ConfigMap `mosquitto-config`; Deployment and Service `mosquitto`; PVC `policy-weights`; Deployment and Service `policy-store` (MinIO) | Terraform with `enable_cloud_sync = true` | MQTT broker with ACL, weights store |
| `cloud-cycle.yaml.tpl` | PVC `dynamodb-data`; Deployments `dynamodb`, `ingestion`, `approval`; Services (`dynamodb`, `mosquitto-external`, `policy-store-external`); ConfigMap and Job `cloud-init`; CronJob `trap-generator` | Terraform with `enable_cloud_sync = true` | NodePorts for the robot on the host network |
| `training-job.yaml.tpl` | Job `${job_name}` | `scripts/render-job.sh training <run_id>` | never by `apply`: a Job starts when it exists |
| `twin-job.yaml.tpl` | Job `${job_name}` | `scripts/render-job.sh twin <run_id>` | same |

## Related

| What | Where |
|---|---|
| Terraform module and variables | [`infra/`](../../infra/README.md) |
| Offline validation (render, policy checks, kubeconform) | `scripts/check-cloud.sh`, `scripts/check_cloud_manifests.py` |
| Live, read-only security check of the running cluster (pods, exposure, secrets, MQTT, buckets, images, known limits); writes a self-contained HTML report to `local-logs/security-report.html` (gitignored) | `scripts/security-check.sh` (needs `jq`; uses `tools/k3s.sh` get verbs and anonymous GETs only), `scripts/security-report.py` |
| Services deployed here | [`../cloud`](../cloud/README.md) |
| Bridge allow-lists in the ConfigMaps | [`../bridge`](../bridge/README.md) |
| Cycle diagram | `docs/architecture.md` section 4 |

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Editing a `.tpl` | `${...}` is Terraform syntax | validate with `scripts/check-cloud.sh`, which renders several variants |
| Policy checks | every container needs a `livenessProbe`; no privileged containers (see the script for the full list) | read `scripts/check_cloud_manifests.py` before adding a container |
| MinIO images | the upstream ones are no longer pullable | frozen `bitnamilegacy` builds by digest are the default, no security updates (`infra/README.md`) |
| Not verified here | the object lists come from `kind:` and `name:` lines of the files, nothing was rendered | |
