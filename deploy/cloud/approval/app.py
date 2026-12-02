"""Approval dashboard wiring (009b-R16): stdlib HTTP server + boto3 (MinIO, DynamoDB Local). Logic is in approval_core
and web. Reached only by port-forward (`tools/k3s.sh -n vacuum-cloud port-forward deployment/approval 8080:8080`).

Environment: APPROVAL_USER, APPROVAL_PASSWORD (from a Secret), APPROVAL_BIND (127.0.0.1), APPROVAL_PORT (8080), S3_ENDPOINT,
S3_ACCESS_KEY, S3_SECRET_KEY, DYNAMODB_ENDPOINT, AWS_ACCESS_KEY_ID / AWS_SECRET_ACCESS_KEY / AWS_DEFAULT_REGION.
"""
import datetime
import http.server
import logging
import os
import sys

import approval_core as core
import web

log = logging.getLogger("approval")
BUCKET = "policies"
TABLE = "approvals"   # contracts/topics.yaml cloud.tables: partition key run_id
MAX_OBJECT_BYTES = 16 * 1024 * 1024
SECURITY_HEADERS = {
    "Cache-Control": "no-store",
    "Content-Security-Policy": "default-src 'none'; form-action 'self'; frame-ancestors 'none'",
    "X-Content-Type-Options": "nosniff",
    "Referrer-Policy": "no-referrer",
}


class S3Policies:
    """The `policies` bucket; `client` is a boto3 S3 client."""

    def __init__(self, client):
        self.c = client

    def list_run_ids(self) -> list:
        pages = self.c.get_paginator("list_objects_v2").paginate(Bucket=BUCKET, Prefix="candidates/", Delimiter="/")
        return [p["Prefix"].split("/")[1] for page in pages for p in page.get("CommonPrefixes", [])]

    def get(self, key: str):
        try:
            body = self.c.get_object(Bucket=BUCKET, Key=key)["Body"]
        except self.c.exceptions.NoSuchKey:
            return None
        data = body.read(MAX_OBJECT_BYTES + 1)
        if len(data) > MAX_OBJECT_BYTES:
            raise core.ObjectTooLarge(f"{key} is larger than {MAX_OBJECT_BYTES} bytes")
        return data

    def put(self, key: str, data: bytes) -> None:
        self.c.put_object(Bucket=BUCKET, Key=key, Body=data, ContentType="application/json")

    def delete(self, key: str) -> None:
        self.c.delete_object(Bucket=BUCKET, Key=key)


class ApprovalsTable:
    """DynamoDB Local; `client` is a boto3 DynamoDB client. Creates the table if ingestion has not done it yet."""

    def __init__(self, client):
        self.c = client

    def _ensure(self) -> None:
        try:
            self.c.create_table(TableName=TABLE, KeySchema=[{"AttributeName": "run_id", "KeyType": "HASH"}],
                                AttributeDefinitions=[{"AttributeName": "run_id", "AttributeType": "S"}],
                                BillingMode="PAY_PER_REQUEST")
            log.info("created table %s", TABLE)
        except self.c.exceptions.ResourceInUseException:
            pass

    def put_item(self, item: dict) -> None:
        self._ensure()
        typed = {k: {"BOOL": v} if isinstance(v, bool) else {"S": v} for k, v in item.items() if v != ""}
        self.c.put_item(TableName=TABLE, Item=typed)


def make_handler(dashboard: web.Dashboard):
    class Handler(http.server.BaseHTTPRequestHandler):
        timeout = 30            # a silent client does not hold a thread forever
        server_version = "approval"
        sys_version = ""

        def do_GET(self):
            self._serve("GET")

        def do_POST(self):
            self._serve("POST")

        def _length(self):
            raw = self.headers.get("Content-Length", "0")
            return int(raw) if raw.isascii() and raw.isdigit() else None

        def _serve(self, method):
            length = self._length()
            if length is None or length > web.MAX_BODY_BYTES:
                self._send(web.Response(413, "request too large or without a valid length"))
                return
            body = self.rfile.read(length)
            self._send(dashboard.handle(method, self.path, self.headers.get("Authorization"), body))

        def _send(self, response: web.Response):
            data = response.body.encode("utf-8")
            self.send_response(response.status)
            for name, value in {**SECURITY_HEADERS, **response.headers}.items():
                self.send_header(name, value)
            self.send_header("Content-Type", "text/html; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def log_message(self, fmt, *args):   # access log through logging; headers (credentials) are never logged
            log.info("http " + fmt, *args)

    return Handler


def _now_iso() -> str:
    return datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ")


def main() -> int:
    import boto3   # here, so that the tests need no boto3

    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(name)s %(levelname)s %(message)s", stream=sys.stdout)
    env = os.environ
    s3 = boto3.client("s3", endpoint_url=env["S3_ENDPOINT"], aws_access_key_id=env["S3_ACCESS_KEY"],
                      aws_secret_access_key=env["S3_SECRET_KEY"], region_name="us-east-1")
    ddb = boto3.client("dynamodb", endpoint_url=env["DYNAMODB_ENDPOINT"], region_name=env.get("AWS_DEFAULT_REGION", "us-east-1"))
    dashboard = web.Dashboard(S3Policies(s3), ApprovalsTable(ddb), env.get("APPROVAL_USER", ""),
                              env.get("APPROVAL_PASSWORD", ""), _now_iso, log)
    address = (env.get("APPROVAL_BIND", "127.0.0.1"), int(env.get("APPROVAL_PORT", "8080")))
    server = http.server.ThreadingHTTPServer(address, make_handler(dashboard))
    log.info("approval dashboard listening on %s:%d", *address)
    server.serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main())
