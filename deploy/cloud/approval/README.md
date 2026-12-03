# deploy/cloud/approval/

The approval dashboard (009b-R16): lists training candidates under `candidates/` of the policies bucket and copies a passing one
to `approved/`, where the robot's `cloud_sync` downloads it. Standard-library HTTP server; reached only by `port-forward`.

## Resources

| File | Kind | Purpose |
|---|---|---|
| `app.py` | wiring | HTTP server and boto3 (MinIO, DynamoDB Local); env `APPROVAL_USER`, `APPROVAL_PASSWORD`, `APPROVAL_BIND` (127.0.0.1), `APPROVAL_PORT` (8080), `S3_*`, `DYNAMODB_ENDPOINT` |
| `web.py` | request handling | `(method, target, authorization, body)` to `Response`; routes `GET /`, `GET /override`, `POST /approve`, `POST /override`; HTTP basic auth plus an HMAC form token |
| `approval_core.py` | pure logic | `approve()` takes only a candidate with `"pass": true`; `approve_override()` only one with `"pass": false`, needs a reason, writes an override record and logs WARN |
| `pages.py` | pure strings | HTML, every bucket or user value escaped; a failing candidate has only a link to the override page, whose default button is Cancel |
| `test_approval_core.py` | tests | pure tests |
| `Dockerfile` | image | build: `docker build -f deploy/cloud/approval/Dockerfile -t vacuum-cloud-approval:local .` |

Use: `tools/k3s.sh -n vacuum-cloud port-forward deployment/approval 8080:8080`, then `http://127.0.0.1:8080` (secret creation: `infra/README.md`).

## How it guards (PR #105, #106)

| Guard | Rule |
|---|---|
| Pair check | the robot's own checks (weights hash equals the `.sha256` sidecar) before approving |
| Evaluation binding | `eval.json` must carry the sha256 of these weights; one without it counts as unbound and cannot be approved as a pass |
| Form token | HMAC over action, run id and the digests of weights and `eval.json`; random nonce, single use, expires after 15 minutes (`TOKEN_TTL_S`) |
| Override | reason required (max 500 characters), WARN log, `approved/escape_policy.json.override.json` written next to the approved object |

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| More than one replica | tokens and the key are per process | run exactly one |
| Restart | every open form is invalid | reload the page |
| The binding authenticates nothing | the sha256 ties an evaluation to weights, it does not prove who wrote it | treat approval as a human review |
