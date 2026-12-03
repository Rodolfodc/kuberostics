# infra/modules/workloads/

The single Terraform module of `infra/`. It renders the templates in `deploy/k8s/` with `templatefile`, creates the namespace
(`vacuum-cloud` by default, variable `namespace`) and applies every rendered object as a `kubernetes_manifest`.

## Resources

| File | Kind | Purpose |
|---|---|---|
| `main.tf` | module | `locals` render the templates; `kubernetes_namespace_v1.this` (with a `precondition`); `kubernetes_manifest.this` |
| `variables.tf` | inputs | namespace, `ros_distro`, `transport` (`bridge` or `rmw_zenoh`), `allow_unfiltered_rmw_zenoh`, images, resources, weights, `enable_cloud_sync` and its secret names, volume sizes, NodePorts |
| `outputs.tf` | outputs | `transport_node_port`, `manifests`; the root `infra/outputs.tf` exposes `transport_node_port` |

## Related

[`infra/README.md`](../../README.md) (usage and variables in context), [`deploy/k8s`](../../../deploy/k8s/README.md), `scripts/check-cloud.sh` (renders the same templates for several variants).

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| `transport = rmw_zenoh` | refused by a precondition (no ACL, does not meet 009a-R19) | pass `-var allow_unfiltered_rmw_zenoh=true` for measurements only |
| `apply` | changes the cluster | only through `tools/tf.sh`, with confirmation |
| Not verified here | file roles come from reading the files; no `terraform` run | |
