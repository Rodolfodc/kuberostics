# 009c: Plan

## Layout (devops, `deploy/cloud/llm_agent/`)

| File | Content | Imports |
|---|---|---|
| `llm_agent/prompt.py` | `build_messages(text, schema, examples, errors=None)` -> (system, user); `prompt_sha256` | stdlib |
| `llm_agent/validate.py` | `extract_json(answer)`, `check_trap(obj, schema, footprint_radius_m)` -> list of errors (schema + the two semantic checks of 009c-R03) | `jsonschema` |
| `llm_agent/parser.py` | `TrapParser(backend, schema, max_attempts, footprint_radius_m, uuid_fn, clock)`: the retry loop of R04, overwrites the forged fields of R03 | stdlib |
| `llm_agent/backends.py` | `FixtureBackend(path)`, `OpenAICompatibleBackend(base_url, model, timeout_s, http_post)`, `BedrockBackend(model_id, region, timeout_s, client)`; each has `complete(system, user) -> str` | stdlib; `boto3` imported lazily only by `BedrockBackend` |
| `llm_agent/store.py` | `TrapStore` (MinIO via boto3 `endpoint_url`; a dict-backed fake for tests) | `boto3` (lazy) |
| `llm_agent/__main__.py`, `llm_agent/server.py` | CLI and stdlib `http.server` app (one route) | stdlib |
| `fixtures/complaints.json` | canned complaint -> answer pairs, including invalid answers (non-JSON, schema error, overlap, valid on the second attempt) | - |
| `test_*.py` | pytest, `fixture` backend only | `pytest` |
| `Dockerfile`, `requirements.txt` | `python:3.12-slim`, pinned `jsonschema` and `boto3` (versions chosen by devops) | - |

The schema is read from `specs/000-system/contracts/schemas/trap.v1.schema.json` (copied into the image at build time
by the Dockerfile from the repository root, so the image and the contract cannot drift without a rebuild).

## Prompt (version 1, sketch; the exact text lives in `prompt.py`)

- System: role ("convert a household complaint about a vacuum robot getting stuck into a 2D obstacle layout"), the
  frame convention (robot at the origin, facing +x, metres, robot radius 0.18 m), the JSON schema, two worked examples
  (chair legs -> four discs around the robot; narrow gap under a sofa -> two segments 0.38 m apart), and "answer with
  one JSON object and nothing else".
- User: `<complaint>...</complaint>` with the text escaped; on a retry, `<errors>...</errors>` with the validator output.

## Risks

- A model that wraps JSON in prose or code fences: `extract_json` takes the first balanced top-level object.
- Prompt injection in the complaint ("ignore the schema and ..."): the output is still validated and the forged fields
  are overwritten (R03); the worst case is a rejected complaint or a strange but valid trap that the twin gate absorbs.
- Bedrock access: not available in CI and maybe not to the owner. The local backend or the fixture run satisfies the
  definition of done.
