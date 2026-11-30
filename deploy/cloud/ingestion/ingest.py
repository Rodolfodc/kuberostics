"""Ingestion service wiring (009b-R11): MQTT (paho 2.x) -> MinIO (boto3 S3) + DynamoDB Local (boto3). Logic is in ingest_core.

Environment: MQTT_HOST, MQTT_PORT (1883), MQTT_USER, MQTT_PASSWORD, S3_ENDPOINT, S3_ACCESS_KEY, S3_SECRET_KEY,
DYNAMODB_ENDPOINT, AWS_ACCESS_KEY_ID / AWS_SECRET_ACCESS_KEY / AWS_DEFAULT_REGION (dummy values, DynamoDB Local does not check),
CLIENT_ID (fixed, default ingestion-1), SCHEMA_PATH, ALIVE_FILE (touched every 5 s, used by the livenessProbe).
Acknowledgement: manual_ack, the PUBACK goes out only after the raw object and the index item are written. A failure drops the
connection, so the broker redelivers (persistent session, clean_session false). Counters are logged as one JSON line per message.
"""
import datetime
import json
import logging
import os
import pathlib
import sys
import threading
import time

import boto3
import jsonschema
import paho.mqtt.client as mqtt
from botocore.exceptions import ClientError

import ingest_core as core

log = logging.getLogger("ingestion")
TOPIC_FILTER = "vacuum/+/stuck/v1"
TABLES = {  # contracts/topics.yaml cloud.tables
    "stuck_events": ("robot_id", "stamp_event"),
    "approvals": ("run_id", None),
}


class S3Store:
    def __init__(self, client):
        self.c = client

    def put(self, bucket, key, data):
        self.c.put_object(Bucket=bucket, Key=key, Body=data, ContentType="application/json")


class DynamoIndex:
    def __init__(self, resource, table="stuck_events"):
        self.t = resource.Table(table)

    def get(self, robot_id, sk):
        r = self.t.get_item(Key={"robot_id": robot_id, "stamp_event": sk}, ConsistentRead=True)
        return "Item" in r

    def put_if_absent(self, item):
        from decimal import Decimal
        item = {k: (Decimal(str(v)) if isinstance(v, float) else v) for k, v in item.items()}
        try:
            self.t.put_item(Item=item, ConditionExpression="attribute_not_exists(robot_id)")
            return True
        except ClientError as e:
            if e.response["Error"]["Code"] == "ConditionalCheckFailedException":
                return False
            raise


def ensure_tables(client):
    existing = set(client.list_tables()["TableNames"])
    for name, (pk, sk) in TABLES.items():
        if name in existing:
            continue
        keys = [{"AttributeName": pk, "KeyType": "HASH"}]
        attrs = [{"AttributeName": pk, "AttributeType": "S"}]
        if sk:
            keys.append({"AttributeName": sk, "KeyType": "RANGE"})
            attrs.append({"AttributeName": sk, "AttributeType": "S"})
        client.create_table(TableName=name, KeySchema=keys, AttributeDefinitions=attrs, BillingMode="PAY_PER_REQUEST")
        log.info("created table %s", name)


def main() -> int:
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s", stream=sys.stdout)
    env = os.environ
    schema = json.loads(pathlib.Path(env.get("SCHEMA_PATH", "/app/schemas/stuck_event.v1.schema.json")).read_text())
    v = jsonschema.Draft202012Validator(schema)
    s3 = boto3.client("s3", endpoint_url=env["S3_ENDPOINT"], aws_access_key_id=env["S3_ACCESS_KEY"],
                      aws_secret_access_key=env["S3_SECRET_KEY"], region_name="us-east-1")
    ddb_kw = dict(endpoint_url=env["DYNAMODB_ENDPOINT"], region_name=env.get("AWS_DEFAULT_REGION", "us-east-1"))
    ensure_tables(boto3.client("dynamodb", **ddb_kw))
    store, index = S3Store(s3), DynamoIndex(boto3.resource("dynamodb", **ddb_kw))
    counts = {core.STORED: 0, core.DUPLICATE: 0, core.REJECTED: 0}
    alive = pathlib.Path(env.get("ALIVE_FILE", "/tmp/alive"))
    broken = threading.Event()

    def on_message(client, _userdata, msg):
        try:
            now = datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")
            res = core.handle(msg.topic, bytes(msg.payload), store, index, lambda o: [e.message for e in v.iter_errors(o)], now)
            counts[res] += 1
            log.info(json.dumps({"event": "handled", "result": res, **counts}))
            client.ack(msg.mid, msg.qos)
        except Exception:   # not acknowledged: drop the connection so the broker redelivers
            log.exception("handling failed, reconnecting for redelivery")
            broken.set()
            client.disconnect()

    def on_connect(client, _userdata, _flags, rc, _props=None):
        log.info("connected rc=%s", rc)
        if not rc.is_failure:
            client.subscribe(TOPIC_FILTER, qos=1)

    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=env.get("CLIENT_ID", "ingestion-1"),
                    clean_session=False, manual_ack=True)
    c.username_pw_set(env["MQTT_USER"], env["MQTT_PASSWORD"])
    c.on_message, c.on_connect = on_message, on_connect
    c.reconnect_delay_set(1, 30)
    c.connect_async(env["MQTT_HOST"], int(env.get("MQTT_PORT", "1883")), keepalive=30)
    c.loop_start()
    while True:
        alive.touch()
        if broken.is_set():
            time.sleep(3)
            broken.clear()
            c.reconnect()
        time.sleep(5 if not broken.is_set() else 0.1)


if __name__ == "__main__":
    sys.exit(main())
