# 009c: Tasks

**Priority: lowest of all specs; first in the cut order (Art. IX.3).** Not cut by owner decision (2026-11-29). Start only
when devops is free of 009a and 009b Tier A work. All tasks are owner devops; there are no ros-dev, sim-operator or
rl-trainer tasks (the trap adapter of 009b T938 already reads LLM traps).

## Tier A: independent of everything except the committed trap schema (can start on 2026-11-30)

- [ ] **T950** [P] Pure core: `prompt.py`, `validate.py`, `parser.py`, `FixtureBackend`, the fixture file, and pytest
  tests for every case of 009c-R02 to R04 (valid, retry then valid, never valid, non-JSON, overlap, forged fields
  overwritten, text length limits). Runs in Docker, no network. Owner: devops. Depends on: none. (009c-R01 to R04)

## Tier B

- [ ] **T951** [P] `OpenAICompatibleBackend` and `BedrockBackend` with injected fake clients (request shape, timeout,
  error -> failed attempt); `bedrock_model_id` required. Owner: devops. Depends on: T950. (009c-R05, R06)
- [ ] **T952** [P] CLI, stdlib HTTP server, `TrapStore`, Dockerfile; manifest behind `enable_llm_agent` in `infra/` and the
  `deploy/k8s` template; `scripts/check-cloud.sh` passes. Owner: devops. Depends on: T950; for the store layout, 009b T932
  (buckets). (009c-R01, R04, R07)

## Tier C

- [ ] **T953** Manual smoke run with a real backend (local OpenAI-compatible server or Bedrock, whichever the owner has),
  three complaints, note in `deploy/measurements/llm-agent-smoke.md`; check that an accepted trap appears under
  `traps/llm/` and that the 009b split classifies it. Owner: devops. Depends on: T951, T952, 009b T932. (009c-R04, R08)

## Schedule (suggested)

| Date | devops (second agent, if available) |
|---|---|
| 2026-11-30 or 12-01 | T950 |
| 2026-12-02 | T951, T952 |
| 2026-12-03 | T953 (optional) |
| 2026-12-04 | freeze |

## Traceability

| Requirement | Tasks |
|---|---|
| 009c-R01 | T950, T952 |
| 009c-R02, R03 | T950 |
| 009c-R04 | T950, T952, T953 |
| 009c-R05, R06 | T951 |
| 009c-R07 | T952 |
| 009c-R08 | T953 |
