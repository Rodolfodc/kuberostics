"""Object storage of the cloud Jobs: the same four calls over MinIO (S3) or over a local directory.

Toolbox (D-19): bytes in and out, no policy. `boto3` is imported only when an S3 store is built, so everything else
runs and is tested without it or a network.
"""
from pathlib import Path
from typing import List, Mapping, Optional


class DirectoryStore:
    """`<root>/<bucket>/<key>`. Used by the tests and for a local dry run (`S3_ENDPOINT=file:///path`)."""

    def __init__(self, root):
        self.root = Path(root)

    def list_keys(self, bucket: str) -> List[str]:
        base = self.root / bucket
        return sorted(p.relative_to(base).as_posix() for p in base.rglob('*') if p.is_file())

    def get(self, bucket: str, key: str, limit: Optional[int] = None) -> Optional[bytes]:
        """The object, or its first `limit` bytes; None when there is no such key."""
        p = self.root / bucket / key
        if not p.is_file():
            return None
        with p.open('rb') as f:
            return f.read(-1 if limit is None else limit)

    def put(self, bucket: str, key: str, data: bytes) -> None:
        p = self.root / bucket / key
        p.parent.mkdir(parents=True, exist_ok=True)
        p.write_bytes(data)

    def delete(self, bucket: str, key: str) -> None:
        (self.root / bucket / key).unlink(missing_ok=True)


class S3Store:
    """`client` is a boto3 S3 client."""

    def __init__(self, client):
        self.c = client

    def list_keys(self, bucket: str) -> List[str]:
        pages = self.c.get_paginator('list_objects_v2').paginate(Bucket=bucket)
        return sorted(o['Key'] for page in pages for o in page.get('Contents', []))

    def get(self, bucket: str, key: str, limit: Optional[int] = None) -> Optional[bytes]:
        try:
            return self.c.get_object(Bucket=bucket, Key=key)['Body'].read(limit)
        except self.c.exceptions.NoSuchKey:
            return None

    def put(self, bucket: str, key: str, data: bytes) -> None:
        self.c.put_object(Bucket=bucket, Key=key, Body=data, ContentType='application/json')

    def delete(self, bucket: str, key: str) -> None:
        self.c.delete_object(Bucket=bucket, Key=key)


def store_from_env(env: Mapping[str, str]):
    """`S3_ENDPOINT` with `S3_ACCESS_KEY` and `S3_SECRET_KEY` (the Job templates), or a `file://` directory."""
    endpoint = env['S3_ENDPOINT']
    if endpoint.startswith('file://'):
        return DirectoryStore(endpoint[len('file://'):])
    import boto3
    return S3Store(boto3.client('s3', endpoint_url=endpoint, aws_access_key_id=env['S3_ACCESS_KEY'],
                                aws_secret_access_key=env['S3_SECRET_KEY'], region_name='us-east-1'))
