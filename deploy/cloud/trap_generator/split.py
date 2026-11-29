"""Train / held-out split of the trap pool (009b-R13). Fixed rule, so producer, training Job and twin agree without coordination:
first hex digit of sha256(trap_id): '0' to 'c' train, 'd' to 'f' held out (3/16, about 19 %). Copy verbatim into rl/ (same vectors in split_vectors.json)."""
import hashlib


def is_heldout(trap_id: str) -> bool:
    return hashlib.sha256(trap_id.encode("utf-8")).hexdigest()[0] in "def"
