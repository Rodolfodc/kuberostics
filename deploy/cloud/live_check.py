"""Helper of scripts/check-cloud-live.sh, run inside the ingestion image with the repository mounted read-only. Not a unit test.
publish: sends events as the user robot1 (valid, duplicate, invalid, and one to another robot's prefix over MQTT 3.1.1 and 5).
verify: checks what ingestion stored. traps: no argument needed beyond the environment."""
import json
import os
import sys
import threading

import boto3
import paho.mqtt.client as mqtt

E = os.environ


def event(event_id="aa" * 16, robot_id="robot1"):
    return {"schema": "vacuum-stuck-event/1", "event_id": event_id, "robot_id": robot_id, "robot": "myrobot", "stamp": 100.25,
            "cause": "NO_PROGRESS", "pose": {"frame": "map", "x": 1.0, "y": 2.0, "yaw": 0.1},
            "scan": {"angle_min": -0.5, "angle_increment": 0.1, "range_max": 5.0, "ranges": [0.5, 0.6, None, 0.7, 0.8, 0.9, 1.0, 1.1]}}


def client(proto):
    c = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2, client_id=f"live-{proto}", protocol=proto)
    c.username_pw_set(E["MQTT_USER"], E["MQTT_PASSWORD"])
    c.connect(E["MQTT_HOST"], 1883)
    c.loop_start()
    return c


def pub(c, topic, payload, timeout=5):
    done, rc = threading.Event(), {}

    def on_publish(_c, _u, mid, reason, _p):
        rc["reason"] = str(reason)
        done.set()
    c.on_publish = on_publish
    info = c.publish(topic, payload, qos=1)
    return {"puback": done.wait(timeout), "reason": rc.get("reason")}


def s3():
    return boto3.client("s3", endpoint_url=E["S3_ENDPOINT"], aws_access_key_id=E["S3_ACCESS_KEY"],
                        aws_secret_access_key=E["S3_SECRET_KEY"], region_name="us-east-1")


def keys(c, bucket, prefix=""):
    return [o["Key"] for o in c.list_objects_v2(Bucket=bucket, Prefix=prefix).get("Contents", [])]


def main(cmd):
    if cmd == "publish":
        out = {}
        c = client(mqtt.MQTTv311)
        out["valid"] = pub(c, "vacuum/robot1/stuck/v1", json.dumps(event()))
        out["duplicate"] = pub(c, "vacuum/robot1/stuck/v1", json.dumps(event()))
        out["invalid"] = pub(c, "vacuum/robot1/stuck/v1", b"{not json")
        out["other_prefix_v311"] = pub(c, "vacuum/robot2/stuck/v1", json.dumps(event("bb" * 16, "robot2")))
        c.disconnect()
        c5 = client(mqtt.MQTTv5)
        out["other_prefix_v5"] = pub(c5, "vacuum/robot2/stuck/v1", json.dumps(event("bb" * 16, "robot2")))
        c5.disconnect()
        print(json.dumps(out))
    elif cmd == "verify":
        c = s3()
        ddb = boto3.client("dynamodb", endpoint_url=E["DYNAMODB_ENDPOINT"], region_name="us-east-1")
        items = ddb.query(TableName="stuck_events", KeyConditionExpression="robot_id = :r",
                          ExpressionAttributeValues={":r": {"S": "robot1"}})["Items"]
        res = {"raw_robot1": keys(c, "stuck-raw", "robot1/"), "raw_robot2": keys(c, "stuck-raw", "robot2/"),
               "rejected": len(keys(c, "stuck-rejected")), "index_items_robot1": len(items),
               "index_items_robot2": ddb.query(TableName="stuck_events", KeyConditionExpression="robot_id = :r",
                                               ExpressionAttributeValues={":r": {"S": "robot2"}})["Count"]}
        print(json.dumps(res))
        ok = res["raw_robot1"] == ["robot1/" + "aa" * 16 + ".json"] and res["rejected"] == 1 and res["index_items_robot1"] == 1 \
            and not res["raw_robot2"] and res["index_items_robot2"] == 0
        sys.exit(0 if ok else 1)
    elif cmd == "traps":
        c = s3()
        print(json.dumps({"traps": keys(c, "traps", "stuck/")}))


if __name__ == "__main__":
    main(sys.argv[1])
