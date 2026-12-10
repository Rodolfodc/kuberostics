# Kuberostics: autonomous vacuum robot (IA368II 2026S2)

Final project of the course IA368II (FEEC/UNICAMP). A vacuum robot in the *House* scene of CoppeliaSim,
on ROS 2 Jazzy and ROS 2 Lyrical, integrated with the *Robot LifeCycle manager* of the `IA368II` repository
without changing its code, with an escape policy learned by reinforcement learning and a
cloud service emulated on K3s.

## Architecture

![Kuberostics architecture: simulator, bridges, robot stack, cloud boundary and cloud](docs/diagrams/archify/architecture-overview.png)

The diagram is generated with archify (labels are in Portuguese). Three ways to look at it (download the HTML files and open them in a browser, since GitHub shows HTML only as source):

| View | File | Notes |
|---|---|---|
| Interactive 2D, with hover details | [`architecture-overview.html`](docs/diagrams/archify/architecture-overview.html) | zoom, search and focus |
| Rotatable 3D | [`architecture-3d.html`](docs/diagrams/archify/architecture-3d.html) | drag to rotate, right-drag to pan, wheel to zoom, click a block to see its flows; rebuilt from [`3d-src/`](docs/diagrams/archify/3d-src/build.sh) |
| Vector | [`architecture-overview.svg`](docs/diagrams/archify/architecture-overview.svg) | same content as the image above |

More archify pages: [`architecture-built-so-far.html`](docs/diagrams/archify/architecture-built-so-far.html) (what existed on 2026-11-24) and [`project-status-explainer.html`](docs/diagrams/archify/project-status-explainer.html).

The system has five layers:

| Layer | What it is |
|---|---|
| 1. Simulator | CoppeliaSim with the House scene runs on the host and is reached only through its ZeroMQ Remote API (port 23000). It does not run in a container and does not use the ROS plugin of the simulator. |
| 2. Simulation bridges | Python nodes translate laser, odometry, wheel commands and the charging-base signal between the simulator and ROS 2. |
| 3. Robot stack (ROS 2) | A hierarchical state machine (`supervisor`) drives coverage, escape, mapping and exploration, Nav2, docking and detection. A single node (`twist_mux`) publishes the final velocity and a stop guard has top priority. |
| 4. Cloud boundary | Two separate paths. A Zenoh bridge is the only thing that crosses the ROS graph (compressed camera image up, detections down). `cloud_sync` sends stuck events over MQTT and downloads approved policy weights over HTTP, only while the robot is charging on the base. |
| 5. Cloud (local Kubernetes) | MQTT broker, ingestion, trap generator, training and evaluation Jobs, an approval page and a policy store, on a local k3d cluster created with Terraform. |

How it fits together: the robot cleans without any network. When it gets stuck it escapes with a scripted routine and logs the event. When it docks to charge, it sends the logged events to the cloud, which turns them into training scenarios, trains an escape policy with reinforcement learning (PPO followed by an evolution strategy), evaluates it on held-out scenarios and offers it for a human to approve. The robot downloads approved weights and loads them only while charging; if the policy fails, the scripted escape takes over. The other diagrams (Mermaid, per module and per flow) are in [`docs/architecture.md`](docs/architecture.md).

## Quick start

| I want to | Run | More |
|---|---|---|
| Install everything on a new machine | `scripts/setup_env.sh` | [Installing on another machine](#installing-on-another-machine) |
| Run the tests | `scripts/test-docker.sh jazzy` | [Installing on another machine](#installing-on-another-machine) |
| Start the simulator and run the robot | follow the guide | [docs/INSTALL-AND-RUN.md](docs/INSTALL-AND-RUN.md), demo script in [docs/demo/DEMO.md](docs/demo/DEMO.md) |
| Understand the cloud and RL parts | read the explainers | [cloud](docs/demo/cloud-explained.md), [RL](docs/demo/rl-explained.md) |
| See the current status | read the status page | [docs/STATUS.md](docs/STATUS.md) |

## How the repository is developed

Spec-driven development. The reading order is:

1. `.specify/memory/constitution.md`: principles that no spec may violate.
2. `specs/000-system/`: system boundaries, inherited contract, decisions and the executable contract (`contracts/topics.yaml`).
3. `specs/NNN-*/`: one folder per feature, with three files:
   - `spec.md`: what and why, with EARS requirements;
   - `plan.md`: how;
   - `tasks.md`: steps traceable to the requirements.

The layout follows GitHub Spec Kit, so its `/specify`, `/plan` and `/tasks` commands work here.
Using Spec Kit is optional.

## Diagrams

`docs/architecture.md` gathers the architecture diagrams and the communication flows in Mermaid, which GitHub renders directly (overview, motion, offload, cloud cycle, docking, folder map). The sources live in `docs/diagrams/*.mmd` and the generated images in `docs/diagrams/render/`; the archify pages (2D, rotatable 3D) are in `docs/diagrams/archify/`. See [docs/diagrams](docs/diagrams/README.md).

## Status

All specs in `specs/` are drafts for review; task progress is in each `tasks.md`.

| Area | On `main` |
|---|---|
| Robot (`src/`) | supervisor, safety, bringup with a stub skeleton, coverage with scripted escape, mapping with SLAM (`slam_toolbox`, PR #95 merged) and room nodes, detection, simulator bridges, docking (spec 012, `vacuum_dock`), cloud sync, contract tests |
| Learned escape (`rl/`, `escape_server`) | 2D training and evaluation; `escape_server` takes `strategy: policy` (opt-in, default `scripted`, weights loaded only in CHARGED); served a real escape with motion in CoppeliaSim (one run, no success-rate claim) |
| Cloud (`deploy/`, `infra/`) | detector offload and cloud-cycle services (ingestion, trap generator, approval dashboard, training and twin Jobs) for a local k3d cluster; one unattended end-to-end loop in CoppeliaSim is recorded in [`tools/sim_bench/CLOUD_SIM_VALIDATION.md`](tools/sim_bench/CLOUD_SIM_VALIDATION.md) (stuck event, upload, training, human approval, policy download) |
| Not yet | LLM agent (spec 009c) |

## Folder map

| Folder | What it holds | README |
|---|---|---|
| `src/` | the 13 `vacuum_*` ROS 2 packages | [src](src/README.md) |
| `specs/` | specification, plan and tasks per feature, and the executable contract | [specs](specs/README.md) |
| `docs/` | architecture diagrams, status page, design notes | [docs](docs/README.md) |
| `rl/` | 2D escape training, evaluation and cloud Jobs | [rl](rl/README.md) |
| `deploy/` | cloud services, Kubernetes templates, bridge config, measurements | [deploy](deploy/README.md) |
| `infra/` | Terraform for the local k3d cluster | [infra](infra/README.md) |
| `docker/` | test and detector images | [docker](docker/README.md) |
| `scripts/` | setup, test, CI, render and cloud-check helpers | [scripts](scripts/README.md) |
| `tools/` | wrappers (`sim.sh`, `k3s.sh`, `tf.sh`), probes, chaos, simulator helpers | [tools](tools/README.md) |
| `models/` | how the CoppeliaSim robot models are built (not versioned) | [models](models/README.md) |
| `.github/` | manual CI and cloud validation workflows | [.github/workflows](.github/workflows/README.md) |

Also at the root: `compose.yaml` (robot-side Zenoh bridge, profile `offload`), `deps.repos` (pinned IA368II), `requirements.txt` (`.venv`), `CLAUDE.md`, `LICENSE`, `NOTICE`. The same map as a diagram: `docs/diagrams/repo-folders.mmd`.

## Working with Claude Code

The project agents, permissions and protection hook live in `.claude/` (tracked). Start Claude Code in this folder. To start it from the folder above instead, run `scripts/link-workspace.sh` once (it creates symlinks to `.claude` and `CLAUDE.md`); `--remove` undoes it.

## Installing on another machine

Ubuntu 24.04 or 26.04.

The project is **Docker-first**: building, testing, probing and rendering diagrams all run in containers, so a machine only needs Docker (installed by the script) and network access to pull the images. ROS 2 on the host is **optional**.

**Optional, not installed by the script:**
- **ROS 2 on the host** (Lyrical or Jazzy, from https://docs.ros.org): only to build outside Docker.
- **llama.cpp:** a local server compatible with the OpenAI API (`http://127.0.0.1:11434/v1`) that the agents use for cheap operational tasks (summarizing logs, drafting boilerplate). The project works without it. Install it by building https://github.com/ggml-org/llama.cpp and downloading a `.gguf` model.

Then:

```bash
git clone https://github.com/Rodolfodc/kuberostics.git && cd kuberostics
scripts/setup_env.sh            # installs what is missing (asks for sudo) and verifies; safe to rerun
scripts/setup_env.sh --check    # only verifies, installs nothing
```

It installs apt packages, Docker, the Docker images (`IMAGES_ALL` in `scripts/setup_env.sh`),
kubectl, k3d, terraform, the firewall for ports 23000-23099, CoppeliaSim 4.10.0, the `.venv` (`requirements.txt`) and the
third-party code (`deps.repos`). The *House* scene (`scene_house.ttt`) lives outside the repository: put it one folder
above the project root. Dependencies of the ROS packages are tracked in their `package.xml` files and installed by rosdep
inside the containers. To build and test:

```bash
scripts/test-docker.sh            # Jazzy and Lyrical, each in a clean container
scripts/check-cloud.sh            # validate Terraform and manifests, no cluster
rl/run.sh python -m pytest        # tests of rl/
scripts/render-diagrams.sh        # regenerate docs/diagrams/render/*.svg
```

## License

Apache License 2.0 (see `LICENSE`). You may use, modify and contribute, as long as you keep the copyright notice
and the `NOTICE` file, which credit the work to Rodolfo Dalla Costa. Third-party material is listed in `NOTICE`.
