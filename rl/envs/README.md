# rl/envs/

Scenario sources of the 2D escape environment that come from outside the synthetic sampler: the traps that the cloud cycle
collects from real stuck events (009b).

## Resources

| File | Kind | Purpose |
|---|---|---|
| `traps.py` | pure logic | a trap (`vacuum-trap/1`, specs 009b and 009c) to a start of `EscapeEnv2D` (009b-R12); traps that cannot be placed or are already front-clear are skipped and counted |
| `split.py` | pure logic | train / held-out split of the trap pool (009b-R13): verbatim copy of `deploy/cloud/trap_generator/split.py` |
| `__init__.py` | package | docstring only |

The env config keys `traps` and `trap_fraction` mix traps with synthetic starts; without them nothing changes.

## Related

[`deploy/cloud/trap_generator`](../../deploy/cloud/trap_generator/README.md) (producer and the split original), [`escape_rl/`](../escape_rl/README.md), tests `rl/tests/test_traps.py`, [`rl/README.md`](../README.md) ("Cloud Jobs").

## Gotchas

| Situation | Effect | What to do |
|---|---|---|
| Changing `split.py` | producer, Job and twin disagree on held-out traps | change both copies, check the test vectors |
| A trap made from one front scan | nothing behind the robot, so reversing is optimistic | read the limits in `rl/README.md` |
