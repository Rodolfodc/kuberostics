"""Shared test support of vacuum_cloud_sync.

ROS domain 232 is this package's single domain (specs/000-system/spec.md section 7). Re-initialising rclpy in the
same domain is flaky (detection conftest), so rclpy tests share ONE module-scoped context (`ros` fixture) and drive
the node callbacks directly where they can. Discovery is restricted to localhost (Art. X).
"""
import json
import os
import pathlib

import pytest

os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ.pop('ROS_LOCALHOST_ONLY', None)
os.environ['ROS_DOMAIN_ID'] = '232'

SCHEMA_DIR_RELATIVE = pathlib.Path('specs') / '000-system' / 'contracts' / 'schemas'


def find_schema_dir():
    """VACUUM_CONTRACT_DIR (the folder holding schemas/) wins; else walk up to specs/000-system/contracts/schemas."""
    env = os.environ.get('VACUUM_CONTRACT_DIR')
    if env:
        return pathlib.Path(env) / 'schemas'
    here = pathlib.Path(__file__).resolve()
    for parent in here.parents:
        if (parent / SCHEMA_DIR_RELATIVE).is_dir():
            return parent / SCHEMA_DIR_RELATIVE
    raise FileNotFoundError(f'{SCHEMA_DIR_RELATIVE} not found above {here}; set VACUUM_CONTRACT_DIR')


@pytest.fixture(scope='session')
def stuck_validator():
    jsonschema = pytest.importorskip('jsonschema')
    with open(find_schema_dir() / 'stuck_event.v1.schema.json', encoding='utf-8') as handle:
        schema = json.load(handle)
    cls = jsonschema.validators.validator_for(schema)
    cls.check_schema(schema)
    return cls(schema)
