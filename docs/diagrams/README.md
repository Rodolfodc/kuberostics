# docs/diagrams/

Mermaid sources (`*.mmd`, the source of truth) and their generated images. `docs/architecture.md` embeds copies of most of
them. Render with `scripts/render-diagrams.sh` (Docker, `minlag/mermaid-cli`), which writes `render/<name>.svg` and
`render/<name>.png` for every `.mmd`, using `mermaid-config.json` and `puppeteer-config.json` from this folder.

## Diagrams

| Source | Shows | Section of `architecture.md` | Status |
|---|---|---|---|
| `a1-overview.mmd` | layers: host simulator, ROS container, K3s | 1 | target |
| `a2-control-and-motion.mmd` | lifecycle managers, orchestrator mode, actions, `twist_mux` inputs and priorities | 2 | built, with dock server |
| `a3-perception-offload.mmd` | detector, throttle, selector, projector | 3 | built; SLAM planned (grey) |
| `a4-cloud-async-cycle.mmd` | spool, ingestion, traps, training, twin, approval, weights | 4 | code on main, no end-to-end run |
| `f1-normal-path.mmd`, `f2-circuit-breaker.mmd`, `f3-selector-decision.mmd` | offload flow, breaker states, selector filters | 5 to 7 | built |
| `f4-failure-and-recovery.mmd` | detector Pod kill and recovery | 8 | measured once locally |
| `f5-dock-sync.mmd` | MQTT sync and weights download in CHARGED | 9 | on main |
| `lifecycle-managers.mmd` | manager membership, sequencer, dock nodes | 10 | built |
| `built-so-far*.mmd` (6 files) | deployment view and five sequences: bring-up, mission, stuck, dock and sync, shutdown | 11 | refreshed: `built-so-far`, `seq3`, `seq4`; others dated 2026-11-29, not re-audited |
| `f6-dock-flow.mmd` | docking and undocking sequence (spec 012) | 12 | on main |
| `dock-strategy.mmd` | strategy selection and wiring | 13 | on main |
| `repo-folders.mmd` | folder map of the repository | 14 | current |
| `end-to-end-architecture.mmd`, `end-to-end-sequence.mmd` | one cleaning scenario with BUILT, STUB, PLANNED tags | not embedded | refreshed for docking and policy |
| `built-so-far-tooling.mmd` | tooling and merged PRs | not embedded | snapshot of 2026-11-24, stale |
| `agentic-workflow.mmd` | agents, review gate (see `docs/agentic-workflow.md`) | not embedded | not re-audited |

## Other files

| Path | What |
|---|---|
| `render/` | generated `.svg` (all) and `.png` (only the `built-so-far*`, `f6-dock-flow` and `lifecycle-managers` ones are tracked); regenerate, never edit |
| `archify/` | `architecture-overview.{png,svg,html}`: the five-layer system diagram shown in the main README (archify, labels in Portuguese, not produced by the render script); `architecture-3d.html`: the same system as a rotatable 3D page (three.js, rebuilt by `archify/3d-src/build.sh`, which needs `three` 0.180.0 and `esbuild` in a `node_modules`); and two standalone HTML explainers from 2026-11-24 (`main` at `c48b385`) |
| `mermaid-config.json` | `htmlLabels: false`, so labels are plain SVG text and open in any viewer |
| `puppeteer-config.json` | points mermaid-cli at the image Chromium, sandbox off (needed in a container) |

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| A `;` in a sequence message or note | parse error ("Expecting ... got ','") | use a comma |
| `%%` comment lines | not copied into `architecture.md` | keep status notes there |
| Render needs Docker and the pinned image | first run pulls it | run `scripts/setup_env.sh` once, or let Docker pull |
| The other documentation branch adds `rl-*.mmd` | the render script renders every `.mmd` present | render after merging, not before |

Related: [docs/README.md](../README.md), `specs/000-system/contracts/topics.yaml`.
