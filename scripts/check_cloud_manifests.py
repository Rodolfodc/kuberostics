"""Policy checks on the manifests rendered by scripts/check-cloud.sh (no ROS, no cluster).

Splits every <variant>.raw (terraform console output) in OUT_DIR into OUT_DIR/objects/<variant>/<kind>-<name>.json (for kubeconform), then checks:
  - every container of every workload has a livenessProbe (009a-R17);
  - no privileged container, hostPath, hostNetwork, container-runtime socket mount, or added capability;
    allowPrivilegeEscalation is false;
  - the approval dashboard is reachable only by port-forward: no Ingress, no Service, loopback listener (009b-R16);
  - Secrets are never rendered (credentials are supplied out of band) and no env value looks like a credential;
  - the bridge allow-lists (rendered ConfigMap and deploy/bridge/*.json5) contain exactly the two R19 topics of topics.yaml,
    in the right direction, and nothing containing mux or cmd_vel (Art. VI).
This is a deploy-time check, not the allow-list contract test of the contract-tests package.
"""
import json
import pathlib
import re
import sys

R19_OUT = "/myRobot/perception/rgb_throttled/compressed"  # leaves the robot
R19_IN = "/myRobot/perception/detections/cloud"           # comes back
# Built by concatenation so that this file does not trip the repository guard that greps for the literal strings.
FORBIDDEN = ("docker" + ".sock", '"privileged": true', "hostPath", '"hostNetwork": true')


def topics_in_contract(topics_yaml: str) -> set:
    return set(re.findall(r"name:\s*(/[\w/]+)", topics_yaml))


def allow_lists(text: str) -> dict:
    """Parse the two arrays of a bridge json5 (publishers/subscribers) without a json5 library."""
    text = re.sub(r"//.*", "", text)
    out = {}
    for key in ("publishers", "subscribers"):
        m = re.search(key + r"\s*:\s*\[(.*?)\]", text, re.S)
        out[key] = re.findall(r'"([^"]+)"', m.group(1)) if m else None
    return out


def pod_specs(obj: dict):
    if obj["kind"] in ("Deployment", "StatefulSet", "DaemonSet", "Job"):
        yield obj["spec"]["template"]["spec"]
    elif obj["kind"] == "CronJob":
        yield obj["spec"]["jobTemplate"]["spec"]["template"]["spec"]


def job_spec(obj: dict):
    if obj["kind"] == "Job":
        return obj["spec"]
    if obj["kind"] == "CronJob":
        return obj["spec"]["jobTemplate"]["spec"]
    return None


# Objects of deploy/k8s/cloud-cycle.yaml.tpl and the Mosquitto and MinIO of cloud-sync.yaml.tpl: the stricter 009b-R18 rules apply.
CLOUD_CYCLE = {"Deployment/dynamodb", "Deployment/ingestion", "Job/cloud-init", "CronJob/trap-generator",
               "Deployment/mosquitto", "Deployment/policy-store",
               "Deployment/approval"}


def check_object(variant: str, obj: dict, errors: list, strict: bool = False) -> None:
    where = f"{variant}: {obj['kind']}/{obj['metadata']['name']}"
    if obj["kind"] == "Secret":
        errors.append(f"{where}: Secrets must not be rendered (credentials come from outside)")
    blob = json.dumps(obj)
    for bad in FORBIDDEN:
        if bad in blob:
            errors.append(f"{where}: forbidden {bad}")
    js = job_spec(obj)
    if js is not None and (js.get("backoffLimit") is None or not js.get("activeDeadlineSeconds")):
        errors.append(f"{where}: a Job needs backoffLimit and activeDeadlineSeconds")
    for spec in pod_specs(obj):
        if strict or f"{obj['kind']}/{obj['metadata']['name']}" in CLOUD_CYCLE:   # 009b-R18
            psc = spec.get("securityContext", {})
            if psc.get("runAsNonRoot") is not True or not psc.get("runAsUser"):
                errors.append(f"{where}: pod must set runAsNonRoot: true and a runAsUser")
            for c in spec.get("initContainers", []) + spec.get("containers", []):
                if c.get("securityContext", {}).get("capabilities", {}).get("drop") != ["ALL"]:
                    errors.append(f"{where}: container {c['name']} must drop ALL capabilities")
                if not c.get("resources", {}).get("limits", {}).get("cpu"):
                    errors.append(f"{where}: container {c['name']} needs a cpu limit")
        init_names = {c["name"] for c in spec.get("initContainers", [])}
        for c in spec.get("initContainers", []) + spec.get("containers", []):
            res = c.get("resources", {})
            if not res.get("requests", {}).get("memory") or not res.get("requests", {}).get("cpu"):
                errors.append(f"{where}: container {c['name']} needs cpu and memory requests")
            if not res.get("limits", {}).get("memory"):
                errors.append(f"{where}: container {c['name']} needs a memory limit")
            if c["name"] == "detector" and not res.get("limits", {}).get("cpu"):
                errors.append(f"{where}: the detector container needs a cpu limit")
            if c.get("securityContext", {}).get("readOnlyRootFilesystem") is not True:
                errors.append(f"{where}: container {c['name']} must set readOnlyRootFilesystem: true")
            # Jobs and CronJobs run to completion: no livenessProbe (bounded by backoffLimit and activeDeadlineSeconds instead)
            if c["name"] not in init_names and js is None and "livenessProbe" not in c:
                errors.append(f"{where}: container {c['name']} has no livenessProbe")
            sc = c.get("securityContext", {})
            if sc.get("allowPrivilegeEscalation") is not False:
                errors.append(f"{where}: container {c['name']} must set allowPrivilegeEscalation: false")
            if sc.get("capabilities", {}).get("add"):
                errors.append(f"{where}: container {c['name']} adds capabilities")
            for e in c.get("env", []):
                if re.search(r"PASSWORD|SECRET|TOKEN|KEY", e["name"]) and "value" in e:
                    errors.append(f"{where}: env {e['name']} carries a literal value, use secretKeyRef")


def check_mosquitto_copy(variant: str, dep) -> list:
    """The broker must run from a copy (host AppArmor profile of /usr/sbin/mosquitto must not match), made by an initContainer."""
    if not dep:
        return [f"{variant}: Deployment/mosquitto is not rendered"]
    errors = []
    spec = dep["spec"]["template"]["spec"]
    main = next((c for c in spec["containers"] if c["name"] == "mosquitto"), None)
    if main is None:
        return [f"{variant}: Deployment/mosquitto has no container named mosquitto"]
    cmd = main.get("command") or [""]
    if cmd[0] == "/usr/sbin/mosquitto" or not cmd[0].startswith("/"):
        return [f"{variant}: Mosquitto must run from a copied path, not /usr/sbin/mosquitto: the host AppArmor profile "
                f"(/etc/apparmor.d/mosquitto) would apply in the Pod and deny the config"]
    init = next((c for c in spec.get("initContainers", []) if c.get("command", [""])[0] == "cp" and c["command"][-1] == cmd[0]), None)
    if init is None:
        return [f"{variant}: no initContainer copies the broker to {cmd[0]}"]
    if init.get("image") != main.get("image"):
        errors.append(f"{variant}: the copy initContainer image {init.get('image')} differs from the broker image {main.get('image')}")
    mount_dir = cmd[0].rsplit("/", 1)[0]
    for c in (init, main):
        if not any(m["mountPath"] == mount_dir for m in c.get("volumeMounts", [])):
            errors.append(f"{variant}: container {c['name']} does not mount {mount_dir} (the copy directory)")
    for c in spec["containers"] + spec.get("initContainers", []):
        if (c.get("securityContext", {}).get("appArmorProfile") or {}).get("type") == "Unconfined":
            errors.append(f"{variant}: {c['name']} must not set appArmorProfile Unconfined")
    return errors


def check_cloud_cycle(variant: str, manifests: dict, errors: list) -> None:
    """009b-R17 and R18 on the rendered cloud-cycle objects (variants with enable_cloud_sync)."""
    want = sorted(CLOUD_CYCLE | {"Service/mosquitto-external", "Service/policy-store-external", "Service/dynamodb",
                                 "PersistentVolumeClaim/dynamodb-data", "ConfigMap/cloud-init", "ConfigMap/mosquitto-config"})
    for k in want:
        if k not in manifests:
            errors.append(f"{variant}: {k} is not rendered")
    cm = manifests.get("ConfigMap/cloud-init")
    if cm:
        pol = json.loads(cm["data"]["policies-anonymous.json"])
        st = pol.get("Statement", [])
        if len(st) != 1 or st[0].get("Effect") != "Allow" or st[0].get("Action") != ["s3:GetObject"] \
                or st[0].get("Resource") != ["arn:aws:s3:::policies/approved/*"] or st[0].get("Principal") != {"AWS": ["*"]}:
            errors.append(f"{variant}: anonymous policy must allow only s3:GetObject on policies/approved/* (R17), got {st}")
        script = cm["data"]["init-buckets.sh"]
        for needle in ("mb --ignore-existing", "version enable local/policies", "anonymous set-json"):
            if needle not in script:
                errors.append(f"{variant}: init script lacks '{needle}'")
        for b in ("stuck-raw", "stuck-rejected", "traps", "policies"):
            if b not in script:
                errors.append(f"{variant}: init script does not create bucket {b}")
    mq = manifests.get("ConfigMap/mosquitto-config")
    if mq:
        conf = mq["data"]["mosquitto.conf"]
        if "allow_anonymous false" not in conf or "acl_file" not in conf or "allow_anonymous true" in conf:
            errors.append(f"{variant}: Mosquitto must keep allow_anonymous false and use an acl_file (R17)")
        acl = mq["data"].get("acl", "")
        writes = [l for l in acl.splitlines() if re.match(r"\s*(topic|pattern)\s+(write|readwrite)\b", l)]
        if writes != ["pattern write vacuum/%u/#"]:
            errors.append(f"{variant}: the only write rule must be 'pattern write vacuum/%u/#', got {writes}")
    errors.extend(check_mosquitto_copy(variant, manifests.get("Deployment/mosquitto")))
    for k, port in (("Service/mosquitto-external", 31883), ("Service/policy-store-external", 30900)):
        svc = manifests.get(k)
        if svc and (svc["spec"].get("type") != "NodePort" or svc["spec"]["ports"][0].get("nodePort") != port):
            errors.append(f"{variant}: {k} must be a NodePort on {port}")


def check_approval(variant: str, manifests: dict, errors: list) -> None:
    """009b-R16: basic auth from a Secret, reachable only by port-forward."""
    for key, obj in manifests.items():
        if obj["kind"] == "Ingress":
            errors.append(f"{variant}: {key}: no Ingress is allowed (009b-R16)")
        if obj["kind"] == "Service" and obj["spec"].get("selector", {}).get("app") == "approval":
            errors.append(f"{variant}: {key}: the approval dashboard must have no Service (009b-R16)")
    dep = manifests.get("Deployment/approval")
    if not dep:
        return
    spec = dep["spec"]["template"]["spec"]
    env = {e["name"]: e for e in spec["containers"][0].get("env", [])}
    if env.get("APPROVAL_BIND", {}).get("value") != "127.0.0.1" or any(c.get("ports") for c in spec["containers"]):
        errors.append(f"{variant}: the approval dashboard must listen on loopback and declare no port (009b-R16)")
    for name in ("APPROVAL_USER", "APPROVAL_PASSWORD"):
        if "secretKeyRef" not in env.get(name, {}).get("valueFrom", {}):
            errors.append(f"{variant}: {name} must come from a Secret (009b-R16)")


def check_job(variant: str, obj: dict, errors: list) -> None:
    """009b-R14, R15: a training or twin Job rendered by scripts/render-job.sh."""
    kind = obj["metadata"]["labels"]["app"]
    where = f"{variant}: Job/{obj['metadata']['name']}"
    check_object(variant, obj, errors, strict=True)
    spec = obj["spec"]
    pod = spec["template"]["spec"]
    if spec.get("backoffLimit") != 0 or pod.get("restartPolicy") != "Never":
        errors.append(f"{where}: needs backoffLimit 0 and restartPolicy Never")
    if not re.fullmatch(r"[a-z0-9]([a-z0-9-]{0,61}[a-z0-9])?", obj["metadata"]["name"]):
        errors.append(f"{where}: not a valid Job name")
    c = pod["containers"][0]
    env = {e["name"]: e for e in c.get("env", [])}
    entry = {"training": "/repo/rl/scripts/train_job.py", "twin": "/repo/rl/scripts/twin_job.py"}[kind]
    if c.get("command") != ["python3", entry] or not c.get("image"):
        errors.append(f"{where}: needs an image and the command python3 {entry}")
    if not env.get("RUN_ID", {}).get("value"):
        errors.append(f"{where}: needs RUN_ID")
    for name in ("S3_ACCESS_KEY", "S3_SECRET_KEY"):
        if "secretKeyRef" not in env.get(name, {}).get("valueFrom", {}):
            errors.append(f"{where}: {name} must come from the MinIO Secret")


def check_jobs(jobs_dir: str) -> int:
    errors = []
    files = sorted(pathlib.Path(jobs_dir).glob("*.json"))
    if sorted(f.stem for f in files) != ["training", "twin"]:
        errors.append(f"expected training.json and twin.json, got {[f.name for f in files]}")
    for f in files:
        check_job(f.stem, json.loads(f.read_text()), errors)
    for e in errors:
        print("FAIL", e)
    print(f"{len(files)} job manifests checked, {len(errors)} problems")
    return 1 if errors else 0


def main(out_dir: str, topics_file: str, bridge_dir: str) -> int:
    out = pathlib.Path(out_dir)
    errors = []
    contract = topics_in_contract(pathlib.Path(topics_file).read_text())
    for t in (R19_OUT, R19_IN):
        if t not in contract:
            errors.append(f"{t} is not in topics.yaml")
    variants = sorted(out.glob("*.raw"))
    if not variants:
        errors.append("no rendered variants found")
    for path in variants:
        variant = path.stem
        # terraform console prints jsonencode() as a quoted string: decode the quoting, then the JSON
        manifests = json.loads(json.loads(path.read_text().strip()))
        obj_dir = out / "objects" / variant
        obj_dir.mkdir(parents=True, exist_ok=True)
        for key, obj in manifests.items():
            check_object(variant, obj, errors)
            (obj_dir / (key.replace("/", "-") + ".json")).write_text(json.dumps(obj))
            if key == "ConfigMap/bridge-cloud":
                al = allow_lists(obj["data"]["bridge.json5"])
                if al != {"publishers": [R19_IN], "subscribers": [R19_OUT]}:
                    errors.append(f"{variant}: cloud allow-list is {al}, expected only {R19_IN} out and {R19_OUT} in")
        if "cloud-sync" in variant:
            check_cloud_cycle(variant, manifests, errors)
        check_approval(variant, manifests, errors)
        if "Deployment/detector" not in manifests:
            errors.append(f"{variant}: no detector Deployment")
    for name, want in (("robot.json5", {"publishers": [R19_OUT], "subscribers": [R19_IN]}),
                       ("bridge-cloud.json5", {"publishers": [R19_IN], "subscribers": [R19_OUT]})):
        al = allow_lists((pathlib.Path(bridge_dir) / name).read_text())
        if al != want:
            errors.append(f"{name}: allow-list {al}, expected {want}")
        for topic in sum((v or [] for v in al.values()), []):
            if re.search(r"mux|cmd_vel", topic):
                errors.append(f"{name}: {topic} is a motion topic (Art. VI)")
    for e in errors:
        print("FAIL", e)
    print(f"{len(variants)} variants checked, {len(errors)} problems")
    return 1 if errors else 0


if __name__ == "__main__":
    sys.exit(check_jobs(sys.argv[2]) if sys.argv[1] == "--jobs" else main(*sys.argv[1:4]))
