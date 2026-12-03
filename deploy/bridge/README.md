# Bridge hygiene: DDS isolation and client mode (009a-R19)

Q-06 is decided: `zenoh-bridge-ros2dds`. Rules:

- Only the bridge carries traffic between robot and cluster. Every DDS process on both sides (nodes, bridge, recorder) runs with
  `CYCLONEDDS_URI` = `cyclonedds-loopback.xml` (loopback interface, multicast off, unicast discovery on localhost), plus
  `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` and a non-zero `ROS_DOMAIN_ID` (robot side: 50 in the chaos harness, cloud Pod: 232).
  Measured finding: `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` alone is NOT isolation: Cyclone still binds wildcard sockets and a
  peer with `ROS_STATIC_PEERS=<container ip>` discovered the whole graph over eth0. With the loopback file it does not.
- The robot side bridge is a Zenoh client (`client` on the command line and `mode: "client"` in `robot.json5`, with
  `exit_on_failure: false` and retry so it survives the Pod, which holds the router, being killed). The cloud side is the router.
- `tools/chaos/check_dds_isolation.sh` verifies this (outsiders, bridge stopped, client mode, route allow-list).
- Host-network outsider probes hang on a shared host graph and are not part of the check (not verified for the host network).

## Resources

| File | Kind | Purpose | Used by |
|---|---|---|---|
| `robot.json5` | config | robot-side bridge, Zenoh client, allow-list: compressed RGB out, cloud detections in | `compose.yaml` (service `bridge`, profile `offload`), `tools/chaos/local_robot.sh` |
| `bridge-cloud.json5` | config | cloud-side bridge (the router) with the mirrored allow-list | ConfigMap `bridge-cloud` in `deploy/k8s/detector.yaml.tpl` |
| `cyclonedds-loopback.xml` | config | CycloneDDS on loopback only, multicast off | every DDS process on both sides |

Related: [deploy](../README.md), `tools/chaos/check_dds_isolation.sh`, `infra/README.md` ("Transport"), spec 009a-R19.
