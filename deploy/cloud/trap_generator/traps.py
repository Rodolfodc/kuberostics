"""Job entry point of the trap generator (009b-R12): stuck-raw/ -> traps/stuck/. Idempotent, run by hand or as a CronJob.
Environment: S3_ENDPOINT, S3_ACCESS_KEY, S3_SECRET_KEY, SCHEMA_PATH, TRAP_RADIUS_M (2.0), LASER_OFFSETS (JSON, optional override)."""
import json
import os
import pathlib
import sys

import boto3
import jsonschema
from botocore.exceptions import ClientError

import traps_core


class S3Traps:
    def __init__(self, c):
        self.c = c

    def list_events(self):
        for page in self.c.get_paginator("list_objects_v2").paginate(Bucket="stuck-raw"):
            for o in page.get("Contents", []):
                yield o["Key"]

    def get_event(self, key):
        return json.loads(self.c.get_object(Bucket="stuck-raw", Key=key)["Body"].read())

    def has_trap(self, trap_id):
        try:
            self.c.head_object(Bucket="traps", Key=f"stuck/{trap_id}.json")
            return True
        except ClientError as e:
            if e.response["Error"]["Code"] in ("404", "NoSuchKey", "NotFound"):
                return False
            raise

    def put_trap(self, trap_id, trap):
        body = json.dumps(trap, sort_keys=True, indent=1).encode()
        self.c.put_object(Bucket="traps", Key=f"stuck/{trap_id}.json", Body=body, ContentType="application/json")


def main() -> int:
    env = os.environ
    v = jsonschema.Draft202012Validator(json.loads(pathlib.Path(env.get("SCHEMA_PATH", "/app/schemas/trap.v1.schema.json")).read_text()))
    c = boto3.client("s3", endpoint_url=env["S3_ENDPOINT"], aws_access_key_id=env["S3_ACCESS_KEY"],
                     aws_secret_access_key=env["S3_SECRET_KEY"], region_name="us-east-1")
    offsets = json.loads(env["LASER_OFFSETS"]) if env.get("LASER_OFFSETS") else None
    counts = traps_core.run(S3Traps(c), lambda t: [e.message for e in v.iter_errors(t)],
                            float(env.get("TRAP_RADIUS_M", "2.0")), offsets=offsets)
    print(json.dumps({"event": "trap_generator_done", **counts}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
