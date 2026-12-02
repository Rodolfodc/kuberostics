# Agentic development workflow

Specification of how this repository was built with AI coding agents (Claude Code), written to be quoted in the final report of IA368II (FEEC/UNICAMP). Each rule is labelled: **enforced by files** (cited in parentheses: `CLAUDE.md`, `.claude/`, the constitution), **practice** (followed in this project but not written in those files), or **session-reported** (stated by the project owner or orchestrator, not verifiable from the repository). Figures come from `git log` and `gh pr list --state all`, as of commit `b1a86f6` on `origin/main`.

Diagram: `docs/diagrams/agentic-workflow.mmd` (**not rendered**: a CoppeliaSim process was running on the machine when this was written, so `scripts/render-diagrams.sh` was not run; the `.mmd` source is the reference).

## 1. Purpose and principles

The goal is to deliver six ROS 2 modules by 2026-12-04 with a small human team, using agents for most of the typing while keeping the human in control of decisions and merges.

- **Spec-driven.** Requirements are written in EARS with IDs (`NNN-Rxx`) in `specs/NNN-*/spec.md`, with a `plan.md` and a `tasks.md` (tasks `TNNN` that cite requirement IDs, name an owner agent and list dependencies). Specs exist for 000, 001, 003, 005, 008, 009a, 009b, 009c, 011 and 012.
- **Contract first** (constitution Art. I). Every topic, service, action or public parameter is first in `specs/000-system/contracts/topics.yaml`, in the same commit as the code that uses it. Only one contract change is in flight at a time.
- **Traceability** (Art. VIII). Tests cite the requirement they verify, commits cite the task ID.
- **Third-party code is read-only** (Art. II) and **motion safety** (Art. VI) are articles, not conventions: the reviewer checks them and a hook blocks some violations.
- **The human owns the merge.** Agents may open pull requests (PRs); merging, amending the constitution, and the cut order of Art. IX (LLM agent, then cloud retraining, then RL policy) are human decisions.

Scale as of `b1a86f6`: 102 PRs (76 merged, 21 closed without merge, 5 open, including the PR that adds this document); 580 commits reachable from `origin/main`, of which 415 are not merge commits (first commit 2026-11-04).

## 2. Roles

The main Claude Code session is the **orchestrator**: it reads the task, picks the owner by the paths touched, writes a short brief, and routes findings. It does not bypass the gate. Six subagents are defined in `.claude/agents/*.md`, each with a restricted tool list and a write scope. Scoping writes by path makes ownership unambiguous and keeps parallel work from colliding.

| Agent | May write | Tools | Why this scope |
|---|---|---|---|
| architect | `specs/`, `docs/`, `.specify/` (never `constitution.md`) | Read, Grep, Glob, Edit, Write, Bash | Specs and contracts are decided before code; an amended article is proposed, not applied |
| ros-dev | `src/vacuum_*` | same | Owns all node code and tests; the third-party checkout stays untouched; its file says to ask the sim-operator rather than run CoppeliaSim itself |
| devops | `docker/`, `.github/`, `deps.repos`, `compose.yaml`, `scripts/`, `deploy/`, `infra/`, `tools/chaos/`, `tools/k3s.sh`, `tools/tf.sh` | same | Build, CI matrix, cluster; state-changing cluster verbs need confirmation |
| sim-operator | `tools/sim_bench/`, `tools/sim.sh`, `.sim/` | same | Only agent that starts the simulator, through the wrapper |
| rl-trainer | `rl/` | same | Starts only after the RL spec and the steps/s measurement exist |
| reviewer | nothing | Read, Grep, Glob, Bash (read and run tests only) | Independent, fresh context, cannot fix what it judges |

The write scopes are stated in each agent file; they are instructions to the model plus the hook below, not an operating-system sandbox.

## 3. The loop

1. **Task.** From `specs/NNN-*/tasks.md` or from the owner. The orchestrator picks the owner agent by path.
2. **Isolation.** The owner works on a new branch (`feat/`, `docs/`, `fix/`, `chore/`) never on `main` (enforced by files: CLAUDE.md, git workflow). Creating it from a freshly fetched `origin/main` in its own git worktree is practice.
3. **TDD.** Tests first is stated in `ros-dev.md`; citing requirement IDs is Art. VIII. State logic lives in pure-Python classes with no ROS imports; ROS nodes are thin glue. Tests run inside Docker containers (Jazzy and Lyrical), never relying on host installs.
4. **Publish.** Commit citing the task ID (Art. VIII), push, open a PR with base `main` (CLAUDE.md allows opening PRs). Using draft PRs and keeping session links out of PR text are practice.
5. **Reviewer gate.** Runs only on a completed deliverable, not on each iteration. Output: `VERDICT: APPROVED` or `CHANGES_REQUESTED`, each finding with `file:line`, the violated article or requirement ID, what is wrong, the owner agent, and blocking versus suggestion; it must say what it could not check. On `CHANGES_REQUESTED` the orchestrator sends the findings to the owner; the re-review checks the previous findings plus the delta. After 3 rounds without approval the case is escalated to the human.
6. **Merge.** Only the human merges. Nothing is merged without `APPROVED`.

## 4. Guardrails

- **Permissions** (`.claude/settings.json`). Allowed without asking: `colcon`, `pytest`, read-only `git` verbs, `tools/sim.sh`, read-only cluster and Terraform verbs, `docker`, and also `tools/k3s.sh up|down|delete|apply` and `tools/tf.sh apply|destroy`. Ask: `git push`, `pip install`. Denied: `sudo`, force push, edits to the third-party checkout. So state-changing cluster and Terraform verbs are **not** gated by the settings; only the devops agent file asks for user confirmation. The owner's rule not to run `terraform apply` or `destroy` is a briefing rule given to agents, not enforced by the settings.
- **Hook** (`.claude/hooks/protect.sh`, a PreToolUse hook on Edit, Write and Bash; exit 2 blocks). It blocks: writes to `src/deps/` (third-party code), to `scene_house.ttt` (the original scene), to `.git/`, and to `.specify/memory/constitution.md`; force push and `--force-with-lease`; hard reset, forced clean and discarding the whole working tree; `pkill`/`killall`; `docker.sock` and `--privileged`; recursive forced removal of root or home.
- **Wrappers for dangerous tools.** `tools/sim.sh` (works on a copy of the scene and kills only the PID it started), `tools/k3s.sh` (local k3d cluster, own kubeconfig), `tools/tf.sh` (fixed to `infra/`).
- **Local-only artifacts.** Logs, raw CSV and temporary outputs are gitignored; no secrets in images or in git; the scene file is never committed.
- **Two-distro gate** (Art. X). Every package must build and pass tests on ROS 2 Jazzy and Lyrical; a test passing on only one counts as a failure. Distro-dependent third-party defaults are set explicitly (`use_stamped: false` on `twist_mux`, `enable_stamped_cmd_vel: false` on Nav2 nodes).

## 5. Shared scarce resources and parallelism

- **Simulator.** One user at a time per instance and port; the Remote API can execute code, so it stays on localhost. The sim-operator owns it; rl-trainer may also use it, but only through `tools/sim.sh` and one port per instance.
- **CPU.** `scripts/test-docker.sh` accepts an optional `--cpus=N` flag (not the default) to cap a test container, which also reproduces CPU-starved, CI-like flakiness; load-sensitive tests exist (see section 9).
- **Worktrees.** Each agent has its own worktree and branch, so parallel agents never switch branches under each other.
- **Cost.** Prefer a short brief to a fresh agent over resuming a huge context; limit the number of heavy agents running at once (the owner's working rule is at most 2).

## 6. Local LLM as auxiliary

A local llama.cpp server (OpenAI-compatible, localhost, optional) takes operational chores: summarizing logs, drafting boilerplate, reformatting, quick lookups, and generating draft diagrams. Any read-only tool access it has lives in a local helper outside this repository. It is never used for contract, safety or architecture decisions (Art. I, II, VI), its output is a draft that is reviewed before commit, and no task may depend on it (CLAUDE.md, "Local LLM"). Its purpose is to save paid-model tokens.

## 7. Evidence rules

- Nothing is called validated without counts (n): number of runs, poses, seeds, tests.
- Distinguish **simulator-validated** (a live CoppeliaSim run) from **unit-tested** (pure logic or launch tests without the simulator), and say which one a statement refers to.
- State what was not covered. Commands that were not run are marked "not verified", not "verified".
- Facts such as versions and defaults are checked at the source; anything unchecked is marked unverified.

## 8. Case studies of the gate

Cases (a) to (f) are session-reported. Where a commit exists it is cited, but a commit shows only the fix, not the review exchange.

a. **Stranded robot.** The reviewer found a supervisor path that left the robot stranded with `docked` set and no dock goal. The docking PR took 3 review rounds before approval (session-reported). The fix is T1208, commit `25ede65` (merged via #89), whose message reads "no coverage or exploration while docked on any entry, no escape when idle and docked, a cancelled undock stays docked".
b. **Static walls.** Simulator validation showed the House walls were static and non-respondable, so the robot crossed walls; no unit test could reveal it. The fix makes the walls solid at run time in the working copy of the scene, and the original scene was not touched (commit `3fa2b9b`, T1218, with `wall_stop_check` in `4450bfe`).
c. **Overclaiming docs.** Docs that called unrun commands "verified" and diagrams that showed a launch that does not exist were fixed after review (session-reported); the fixes are `8138ba4` ("mark unrun commands as not verified in CLAUDE.md") and `d1cc2a4`.
d. **Executor stall.** An agent investigating flaky tests found a Lyrical-specific stall of the rclpy `MultiThreadedExecutor` and refused to loosen the 005-R34 safety budget (both session-reported). The only repository evidence is the stabilisation commit `b6b07a1` (T512).
e. **Permission layer.** Not repo-verifiable, session-reported: the permission layer refused to start RL training tasks until the owner explicitly released them.
f. **Premature "ready".** Not repo-verifiable, session-reported: the orchestrator once reported a PR as ready without a reviewer run; this was caught and the gate was run.

## 9. Limits and lessons

- **Usage limits.** Practice, session-reported (no file in the repository): usage-limit exhaustion was measured; with a 5-minute prompt-cache TTL, most of the cost was full-context rewrites after pauses. Hence short briefs to fresh agents.
- **Hook false positives.** The text-matching hook sometimes blocks harmless commands (for example, a `rm` or `>` near the third-party path, or a command whose text merely mentions a blocked pattern); such commands are kept inside script files (CLAUDE.md).
- **Flaky tests under load.** Running many test containers on one machine produced timing-sensitive failures; they were fixed by sequencing and bounded waits, not by relaxing safety budgets (case d).
- **Agent files are guidance.** Path scopes are enforced by instructions, the hook and the reviewer, not by the operating system; the reviewer exists because of this.
- **Decisions that stayed with the human.** The cut order (LLM agent, cloud retraining, RL policy); keeping the RL policy although it performs below the scripted escape (the scripted escape remains the fallback, Art. VI.3); which course modules are optional and scheduled last; every merge.
