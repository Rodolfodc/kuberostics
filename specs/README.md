# specs/: specifications

Spec-driven layout (compatible with GitHub Spec Kit): `spec.md` (EARS requirements with IDs, e.g. `001-R04`), `plan.md`,
`tasks.md`. The reading order is in `CLAUDE.md`; the constitution is `.specify/memory/constitution.md`.

| Folder | Topic |
|---|---|
| `000-system` | system boundaries, decisions `D-xx`, open questions `Q-xx`; `contracts/` holds `topics.yaml`, `interfaces.md` and schemas |
| `001-skeleton` | walking skeleton: supervisor, `twist_mux`, stop guard, stubs, contract tests |
| `003-mapping` | rooms, frontier exploration, map saving |
| `005-coverage-and-escape` | coverage, stuck detection, scripted escape, dock requests |
| `008-rl-escape` | learned escape policy (`rl/`) |
| `009a-offload` | detector offload to the cloud, selector, projector |
| `009b-cloud` | cloud cycle: MQTT sync at the dock, retraining Jobs, approved weights |
| `009c-llm-agent` | LLM agent (user complaint to a validated trap JSON) |
| `011-robot-descriptor` | `robot:=<name>` profiles |
| `012-dock` | Nav2 docking, simulated beacon (code in `src/vacuum_dock`, merged with PR #89) |

Specs 002, 004, 006, 007 and 010 are not present. Task status is in each `tasks.md`.
