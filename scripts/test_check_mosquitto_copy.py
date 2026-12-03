"""Failing examples for check_mosquitto_copy (run: python3 scripts/test_check_mosquitto_copy.py)."""
import copy
import pathlib
import sys

sys.path.insert(0, str(pathlib.Path(__file__).parent))
from check_cloud_manifests import check_mosquitto_copy  # noqa: E402

GOOD = {"spec": {"template": {"spec": {
    "initContainers": [{"name": "c", "image": "m:1", "command": ["cp", "/usr/sbin/mosquitto", "/opt/broker/b"],
                        "volumeMounts": [{"name": "v", "mountPath": "/opt/broker"}]}],
    "containers": [{"name": "mosquitto", "image": "m:1", "command": ["/opt/broker/b"],
                    "volumeMounts": [{"name": "v", "mountPath": "/opt/broker"}]}]}}}}


def bad(fn):
    d = copy.deepcopy(GOOD)
    fn(d["spec"]["template"]["spec"])
    return d


assert check_mosquitto_copy("v", GOOD) == []
assert check_mosquitto_copy("v", None)
assert check_mosquitto_copy("v", bad(lambda s: s["containers"][0].update(command=["/usr/sbin/mosquitto"])))
assert check_mosquitto_copy("v", bad(lambda s: s["containers"][0].update(name="other")))
assert check_mosquitto_copy("v", bad(lambda s: s["initContainers"].clear()))
assert check_mosquitto_copy("v", bad(lambda s: s["initContainers"][0].update(image="m:2")))
assert check_mosquitto_copy("v", bad(lambda s: s["containers"][0].update(volumeMounts=[])))
assert check_mosquitto_copy("v", bad(lambda s: s["initContainers"][0].update(volumeMounts=[])))
print("ok")
