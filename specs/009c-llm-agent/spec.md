# 009c: LLM agent (user complaint -> training trap as validated JSON)

Status: draft for review · 2026-11-29 · Depends on: 009b (trap schema `vacuum-trap/1`, MinIO `traps/`, K3s) · Used by:
009b training Job (LLM traps join the train pool)

Optional innovation. **Cut candidate: first in the cut order (Art. IX.3).** The project owner decided on 2026-11-29 not to
cut it, but it has the **lowest priority** of all specs: it starts only when agents are free, and it is the first thing
dropped if the deadline (2026-12-04 23:59) is at risk. This spec was numbered `010-llm-agent` in the spec map of spec 000;
it moved to `009c` because it is part of the cloud cycle (the old number is retired, see spec 000 §3).

## Goal

Let a user describe in plain text where the robot gets stuck ("it always gets trapped between the chair legs in the
kitchen") and turn that text into one training trap, a JSON document valid against `trap.v1.schema.json`, stored in the
same trap pool as the traps made from real stuck events (009b). The LLM output is data for training only.

## Out of scope

- Any ROS interface. The agent is not a node, publishes and subscribes to nothing on the robot graph, and never
  influences motion, the supervisor or the orchestrator. It is **never in the safety path** (Art. VI): its traps only
  change training data, and a policy trained on them still has to pass the twin gate (D-33) and a human approval
  (009b-R16) before it reaches the robot, where it loads only in CHARGED (Art. VII.3).
- The interface of spec 007 (not written). The input is a CLI or an HTTP call.
- Tool use, agents with memory, retrieval. One prompt, one JSON answer, validation, at most `max_attempts` tries.
- Fine-tuning a model, or choosing the best model. The backend is configuration.

## Decisions of this spec

| ID | Status | Decision | Rationale |
|---|---|---|---|
| D-35 | Proposed (architect default, 2026-11-29) | The LLM agent has no ROS interface; it is a cloud-side service (`deploy/cloud/llm_agent/`) with a pure core `TrapParser` and an injected backend: `bedrock` (AWS Bedrock Runtime), `openai_compatible` (any local server with an OpenAI-style `/v1/chat/completions`, e.g. llama.cpp or Ollama), `fixture` (canned answers for CI). Its only output is a trap file validated against the shared schema (D-34). | Keeps it out of the safety path by construction; CI never needs a model or a network; the same schema check applies to LLM and generator traps. |

## Facts this spec relies on (checked 2026-11-29)

| Fact | Value | Source |
|---|---|---|
| Trap schema | `vacuum-trap/1`: robot at the origin facing +x, 1 to 200 discs or segments within +-3 m, `class_hint`, optional `description` and `llm` block | `specs/000-system/contracts/schemas/trap.v1.schema.json` |
| `jsonschema`, `boto3` rosdep keys | exist (`python3-jsonschema`, `python3-boto3`); the service image installs them with pip, pinned | `ros/rosdistro` `rosdep/python.yaml` |
| Bedrock Runtime API | `boto3.client("bedrock-runtime").converse(modelId=..., messages=..., system=..., inferenceConfig=...)`. **Not verified here** (taken from AWS documentation, not re-read; not exercised: no AWS account in CI). Model IDs and regions are **not** chosen: `bedrock_model_id` has no default and must be set. | AWS documentation (unverified) |
| Local model server | CLAUDE.md lists an optional local llama.cpp OpenAI-compatible router; **no task may depend on it**. Tests use the `fixture` backend. | `CLAUDE.md` |

## Requirements (EARS)

Owner devops (path `deploy/cloud/llm_agent/`); no ros-dev or rl-trainer work.

| ID | Requirement | Verification |
|---|---|---|
| 009c-R01 | The agent shall accept a complaint as `POST /complaints` with JSON `{"text": <string>, "robot": <profile name, optional, default "myrobot">}` and as a CLI `python -m llm_agent "<text>" [--robot NAME]`. It shall reject, without calling a backend, a text that is empty or longer than 1000 characters (HTTP 422). | unit |
| 009c-R02 | `TrapParser` shall send one prompt made of a fixed system instruction (the trap schema, the frame convention, two worked examples, "answer with one JSON object only") and the complaint text as **user data** in a delimited block, and shall extract the first top-level JSON object from the answer. The complaint text shall never be placed inside the system instruction. | unit (prompt builder with fixed vectors) |
| 009c-R03 | `TrapParser` shall accept an answer only when it parses as JSON, validates against `trap.v1.schema.json`, and passes the semantic checks: no obstacle overlaps the robot disc of radius `footprint_radius_m` (default 0.18) at the origin by more than 0.01 m, and at least one obstacle lies within 0.5 m of the robot disc. The agent shall overwrite `schema`, `trap_id` (`llm_<uuid4 hex>`), `source` (`llm`), `robot`, `description` (the complaint), `created` and the `llm` block (backend, model, attempts, `prompt_sha256`), so a model cannot forge them. | unit |
| 009c-R04 | When an answer is rejected, `TrapParser` shall retry with the validation errors appended to the user message, up to `max_attempts` (default 3) answers in total. When an answer is accepted it shall write the trap to `traps/llm/<trap_id>.json` (MinIO, 009b layout) and return HTTP 201 `{"trap_id": ...}`. When all attempts fail it shall write nothing, return HTTP 422 with the errors of the last attempt, and log the complaint length (not the text) and the error summary. | unit (fixture backend: valid first try, valid on retry, never valid, non-JSON, schema-valid but overlapping) |
| 009c-R05 | Each backend call shall have a timeout `backend_timeout_s` (default 30 s); a timeout or a backend error counts as a failed attempt. The service shall answer every request within `max_attempts x backend_timeout_s + 5` s. | unit (fake slow backend) |
| 009c-R06 | The backend shall be chosen by configuration `backend` in `{bedrock, openai_compatible, fixture}`. `bedrock` uses `bedrock_model_id` (required, no default) and `aws_region`, with credentials from the standard AWS chain (never from files in git or in the image). `openai_compatible` uses `base_url` and `model`, with the Python standard library for HTTP. `fixture` maps the complaint text to canned answers from a JSON file and is the only backend used in CI. | unit (bedrock and openai_compatible with injected fake clients) |
| 009c-R07 | The service shall run as a Kubernetes Deployment behind `enable_llm_agent` (default false) in `infra/`, reachable by port-forward only, with the security settings of the 009b services; and also locally with one `docker run`. It shall be absent from every robot launch. | `scripts/check-cloud.sh` + inspection |
| 009c-R08 | The training pool shall include LLM traps through the same R13 split of 009b (held-out by `sha256(trap_id)`), so the twin also evaluates on unseen LLM traps. A trap with `source: llm` shall be removable by deleting its object; nothing else refers to it. | inspection (shared rule) |

## Definition of done

- 009c-R01 to R06 unit-tested with the `fixture` backend in Docker (no network, no model).
- One manual run with `openai_compatible` against a local server **or** with `bedrock` (whichever the owner has), recorded
  as a short note in `deploy/measurements/llm-agent-smoke.md`: three complaints, accepted or rejected, attempts used.
  Optional: if neither backend is available, the fixture run counts as done for the course.
- R07 manifest passes `scripts/check-cloud.sh`.

## Open questions

- Q-25: should LLM traps need a human review before training? Not in version 1: the twin gate and the human approval of
  the resulting policy already sit between an LLM trap and the robot. The dashboard could list LLM traps later.
