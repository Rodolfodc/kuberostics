# specs/: specifications

One folder per feature, each with a requirements file, a plan and a task list; `000-system` holds what all of them share (boundaries,
decisions, open questions, the executable contract). Requirements are EARS with IDs, tasks cite requirements, tests cite the
requirement they verify (Art. VIII). Code that implements a spec lives in `src/`, `rl/`, `deploy/` or `infra/`; this folder has none.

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

## Files inside a spec folder

| File | Content |
|---|---|
| `spec.md` | what and why, EARS requirements (`NNN-Rxx`), decisions `D-xx` and open questions `Q-xx` where they apply |
| `plan.md` | how: design, components, order |
| `tasks.md` | tasks (`Txxx`) with owner, dependencies and the requirements they trace to; progress boxes |
| other | `000-system/contracts/{topics.yaml, interfaces.md, schemas/}`, `009a-offload/markers-format.md`, `005-coverage-and-escape/proposal-stuck-manager-recovery.md` |

## Related

| What | Where |
|---|---|
| Constitution (articles that no spec may violate) | `.specify/memory/constitution.md` |
| Diagrams that follow the specs | [`docs/`](../docs/README.md) |
| Code per spec | [`src/README.md`](../src/README.md) (governing spec column), [`rl/`](../rl/README.md), [`deploy/`](../deploy/README.md) |

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| A new topic, service, action or public parameter | the contract tests fail | add it to `contracts/topics.yaml` in the same commit as the code (Art. I) |
| Contract changes | serialized, one in flight | do not edit `topics.yaml` in parallel branches |
| Spec status lines (draft, proposed) | lag behind merged code | check `git log` and `tasks.md`; e.g. `012-dock/spec.md` still says "not validated" while `tools/sim_bench/DOCKING_SIM_VALIDATION.md` records the D-45 run |
