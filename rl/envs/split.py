"""Train / held-out split of the trap pool (009b-R13). Verbatim copy of `deploy/cloud/trap_generator/split.py`; both
sides are tested against `split_vectors.json`, so producer, training Job and twin agree without coordination."""
import hashlib


def is_heldout(trap_id: str) -> bool:
    return hashlib.sha256(trap_id.encode("utf-8")).hexdigest()[0] in "def"
