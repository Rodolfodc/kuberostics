# deploy/cloud/ingestion/

MQTT-to-storage ingestion of stuck events (009b-R11). Subscribes to `vacuum/+/stuck/v1`, validates against the stuck-event
schema, writes the raw object to MinIO (`stuck-raw/`) and an index item to DynamoDB Local, and drops duplicates by `event_id`.

## Resources

| File | Kind | Purpose |
|---|---|---|
| `ingest.py` | wiring | paho 2.x + boto3; manual ack, so PUBACK goes out only after the raw object and the index item are written; touches `ALIVE_FILE` every 5 s for the `livenessProbe` |
| `ingest_core.py` | pure logic | `handle()` of one message with injected `store`, `index`, `validator`; crash-safe order (raw object first, then conditional index put) |
| `test_ingest_core.py` | tests | pure tests of `handle()` |
| `requirements.txt` | data | Python packages (also used by the trap generator image) |
| `Dockerfile` | image | `ENTRYPOINT python3 /app/ingest.py`; build from the repository root: `docker build -f deploy/cloud/ingestion/Dockerfile -t vacuum-cloud-ingestion:local .` |

Environment (from the header of `ingest.py`): `MQTT_HOST`, `MQTT_PORT`, `MQTT_USER`, `MQTT_PASSWORD`, `S3_ENDPOINT`,
`S3_ACCESS_KEY`, `S3_SECRET_KEY`, `DYNAMODB_ENDPOINT`, `CLIENT_ID`, `SCHEMA_PATH`, `ALIVE_FILE`.

## Related

[`../README.md`](../README.md), `scripts/test-cloud-services.sh`, `scripts/check-cloud-live.sh`, `infra/README.md` (secret `ingestion-credentials`),
schema `specs/000-system/contracts/schemas/stuck_event.v1.schema.json`.

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Ingestion uses the MinIO root credentials of the local cluster | broad access | a scoped service account is future work (`infra/README.md`) |
| A failure while storing | connection dropped, broker redelivers (persistent session) | rely on the dedup, do not ack by hand |
