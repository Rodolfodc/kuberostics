# Architecture diagrams

Source of truth: the `.mmd` files in `docs/diagrams/`; the inline blocks below are copies of them (without the `%%`
comment lines). The images in `docs/diagrams/render/` are generated in Docker with:

```bash
scripts/render-diagrams.sh      # docs/diagrams/*.mmd -> docs/diagrams/render/*.svg and *.png (mermaid-cli image)
```

Sections 1 to 9 show the target architecture (with planned parts marked as such); section 10 and section 11 show what
is built on the integration branch (`main_local` at `14e05f7`, 2026-11-29). What runs today, per package: `docs/STATUS.md`.

## 1. Overview

System layers: CoppeliaSim on the host, the ROS 2 container (Jazzy or Lyrical) and the K3s cluster. Grey: IA368II code, unchanged. Green: new. Dashed: optional.

```mermaid
flowchart TB
  subgraph K3S["Local K3s cluster · provisioned by Terraform"]
    ZC["Cluster Zenoh"]
    DET["detector_cloud<br/>yolo11x · Deployment"]
    MQ["Mosquitto"]
    DATA["MinIO · DynamoDB Local"]
    TRAINING["Training jobs + digital twin"]
    DASH["Dashboard"]
    LLM["LLM agent (optional, spec 009c)"]
  end

  subgraph ROBOT["ROS 2 container · Jazzy or Lyrical · namespace /myRobot"]
    SRV["Services<br/>schedule · interface · notifications"]
    ORCH["IA368II orchestrator (unchanged)<br/>CLEANING · AUTODOCKING · CHARGING · CHARGED · IDLE"]
    SUP["Submode supervisor<br/>COVERING · ESCAPING · ESCAPE_FAILED ..."]
    MOTION["Actuators + twist_mux<br/>sole publisher of /myRobot/cmd_vel"]
    BRIDGES["ZeroMQ bridges (2025S2)<br/>laser · camera · odometry · wheels"]
    PERC["Perception<br/>SLAM · rooms · detection · selector · projector"]
    ZR["Transport to the cloud<br/>rmw_zenoh or Zenoh bridge (Q-06)"]
    MQB["cloud_sync (MQTT, HTTP)<br/>(optional, at the dock only)"]
  end

  subgraph HOST["Host"]
    SIM["CoppeliaSim<br/>House scene"]
  end

  SRV -->|"start / stop"| ORCH
  ORCH -->|"mode"| SUP
  SUP -->|"actions and lock"| MOTION
  MOTION -->|"/myRobot/cmd_vel"| BRIDGES
  BRIDGES -->|"sensors"| PERC
  PERC -->|"stuck"| SUP
  BRIDGES <-->|"ZeroMQ :23000"| SIM
  PERC <--> ZR
  ZR <-->|"TCP 7447"| ZC
  ZC <--> DET
  MQB <-->|"MQTT"| MQ
  MQ --> DATA --> TRAINING --> DASH
  LLM -.->|"traps"| TRAINING

  classDef ia368ii fill:#ECEAE4,stroke:#8A8880,color:#2C2C2A
  classDef added fill:#E1F5EE,stroke:#0F6E56,color:#04342C
  classDef optional fill:#FFFFFF,stroke:#0F6E56,stroke-dasharray:4 3,color:#04342C
  class ORCH,BRIDGES ia368ii
  class SUP,MOTION,PERC,SRV,ZR,ZC,DET,MQ,DATA,TRAINING,DASH added
  class MQB,LLM optional
```

## 2. Control and motion

The lifecycle managers (core, nav, optional; started in order only with `with_sequencer:=true`), the orchestrator mode, the supervisor actions and the `twist_mux` inputs with priority. Orange: reuse from the 2025S2 project. Coverage motion goes through Nav2 (D-24): `coverage_server` sends `NavigateToPose` goals and `controller_server` drives on `mux/nav`; `mux/coverage` is reserved and only the stub publishes there. The wheel bridge is the `vacuum_sim_bridge` replacement for the combined model (D-27) or the stock 2025S2 node, never both.

```mermaid
flowchart TB
  subgraph LMIA["IA368II lifecycle_manager (unchanged)"]
    BEH["behaviour_server"]
    MYR["myrobot<br/>battery and base (simulated)"]
    CLE["cleaning_server<br/>stub"]
    DOC["autodocking_server"]
    CHG["charging_server · charged_server"]
  end

  subgraph LMCORE["lifecycle_manager_core"]
    SUP["supervisor"]
    STK["stuck_detector"]
    ESC["escape_server<br/>scripted or RL"]
    COV["coverage_server"]
    STOPG["stop_guard<br/>zero velocity while locked"]
  end

  subgraph LMOPT["lifecycle_manager_optional"]
    MQB["cloud_sync<br/>(cloud:=true)"]
  end

  subgraph LMNAV["lifecycle_manager_nav (Q-09, started after core by lifecycle_sequencer)"]
    NAV["Nav2: bt_navigator → controller_server<br/>enable_stamped_cmd_vel: false"]
  end
  TEL["teleop_twist_keyboard"]
  SCHED["schedule (module 4)"]
  HMI["interface (module 6)"]
  MUX["twist_mux<br/>use_stamped: false"]
  WHEEL["wheel bridge my_robot_cmd_vel_node<br/>vacuum_sim_bridge (D-27) or 2025S2<br/>/cmd_vel → /myRobot/cmd_vel"]
  SIM["CoppeliaSim"]
  SINK(["/myRobot/legacy/cleaning_cmd_vel<br/>no subscriber (D-04)"])

  BEH -->|"/myRobot/behaviour/mode"| SUP
  BEH -->|"mode"| MYR
  BEH -->|"mode"| CLE
  BEH -->|"mode"| DOC
  MYR -->|"battery_state · charging_base"| BEH
  SCHED -->|"/myRobot/start_stop"| BEH
  STK -->|"/myRobot/stuck"| SUP
  SUP -->|"cover_room action"| COV
  SUP -->|"escape action"| ESC
  SUP -->|"/myRobot/notifications"| HMI

  TEL -->|"mux/teleop · 100"| MUX
  ESC -->|"mux/escape · 80"| MUX
  NAV -->|"mux/nav · 60"| MUX
  COV -->|"NavigateToPose goals (D-24)"| NAV
  COV -.->|"mux/coverage · 50 · reserved, stub only"| MUX
  DOC -->|"mux/docking · 40 (remap D-05)"| MUX
  SUP -->|"mux/lock_stop · lock 200"| MUX
  SUP -->|"lock_stop"| STOPG
  STOPG -->|"mux/stop · 250 (D-22)"| MUX
  CLE -->|"remap D-04"| SINK

  MUX -->|"/myRobot/cmd_vel (Twist)"| WHEEL
  WHEEL -->|"ZeroMQ"| SIM

  classDef ia368ii fill:#ECEAE4,stroke:#8A8880,color:#2C2C2A
  classDef added fill:#E1F5EE,stroke:#0F6E56,color:#04342C
  classDef reused fill:#FAEEDA,stroke:#BA7517,color:#412402
  classDef optional fill:#FFFFFF,stroke:#0F6E56,stroke-dasharray:4 3,color:#04342C
  class BEH,MYR,CLE,DOC,CHG ia368ii
  class SUP,STK,ESC,COV,STOPG,SCHED,HMI,MUX,NAV,TEL added
  class WHEEL reused
  class MQB optional
```

## 3. Perception and offload

Only the compressed RGB image goes up to the cloud. Depth and TF stay on the robot, and the projector queries both at the photo timestamp (D-16). As built, `vacuum_detection/launch/detection.launch.py` starts the chain (`offload:=true` adds `image_throttle`, `with_projector:=true` adds the projector) under its own `lifecycle_manager_optional`; the transport is `zenoh-bridge-ros2dds` with the R19 allow-list as an **assumption** (Q-06 awaits the project owner); SLAM is not integrated.

```mermaid
flowchart LR
  subgraph CLOUD["K3s (local k3d)"]
    DC["detector_cloud<br/>yolo11x planned, yolo11n measured on CPU<br/>Deployment + livenessProbe + readinessProbe (marker file after activate)"]
  end

  subgraph ROBOT["Robot"]
    VIS["my_robot_vision_node<br/>(vacuum_sim_bridge, D-27)<br/>/camera · /camera_depth"]
    THR["image_throttle<br/>compressed RGB · 2 Hz · offload:=true only"]
    DL["detector_local<br/>yolo11n · hot standby"]
    SEL["detection_selector<br/>circuit breaker · age · watermark<br/>falls back to local when OPEN"]
    CACHE[("depth cache<br/>by timestamp")]
    TF[("TF")]
    PROJ["projector (with_projector:=true)<br/>2D + depth + TF<br/>at the photo timestamp"]
    SEM["semantic segmentation (2025S2)<br/>/semantic_map"]
    subgraph MAPPING["Mapping (module 2)"]
      SCAN["my_robot_scan_node (vacuum_sim_bridge)<br/>/scan"]
      SLAM["SLAM Toolbox (not integrated)<br/>map_tf static fallback"]
      TOPO["topological segmentation (2025S2)<br/>/topologic_map"]
    end
  end

  VIS -->|"/camera"| THR
  THR -->|"rgb_throttled/compressed<br/>bridge allow-list (assumption)"| DC
  DC -->|"detections/cloud<br/>header = photo header"| SEL
  VIS -->|"/camera"| DL
  DL -->|"detections/local"| SEL
  SEL -->|"/myRobot/perception/detections"| PROJ
  VIS -->|"/camera_depth"| CACHE
  CACHE --> PROJ
  TF --> PROJ
  PROJ -->|"/detections_markers"| SEM
  SCAN --> SLAM --> TOPO -->|"/topologic_map"| SEM
  SEL -->|"offload_status<br/>notifications"| OUT(["interface and logs"])

  classDef reused fill:#FAEEDA,stroke:#BA7517,color:#412402
  classDef added fill:#E1F5EE,stroke:#0F6E56,color:#04342C
  classDef planned fill:#eeeeee,stroke:#777,color:#555
  class TOPO,SEM reused
  class VIS,SCAN,THR,DL,SEL,PROJ,DC added
  class SLAM planned
```

## 4. Cloud and asynchronous cycle (spec 009b)

Code for `cloud_sync`, the ingestion, trap generator and approval services and the training and twin jobs is on `main`; no end-to-end run of this cycle is recorded here (T937). `escape_server` does not load a policy on `main` (T812, PR #77).

Stuck events are spooled on the robot and go up only at the dock (CHARGED), ingestion stores and indexes them, the trap generator (and the optional LLM agent, spec 009c) fill the trap pool, the owner's training Job produces a candidate, the 2D digital twin evaluates it on held-out traps (D-33), the dashboard approves a passing candidate, and `cloud_sync` downloads the weights with a conditional request and drops them as a file that `escape_server` loads under its own CHARGED gate (D-32). Source: `docs/diagrams/a4-cloud-async-cycle.mmd`.

```mermaid
flowchart TB
  subgraph ROBOT["Robot"]
    STK["stuck_detector<br/>StuckEvent with laser and pose"]
    SYNC["cloud_sync (spec 009b)<br/>lifecycle_manager_optional<br/>spool JSONL · network only in CHARGED"]
    LOG[("local spool<br/>stuck_spool.jsonl")]
    PFILE[("policy_path<br/>weights + .sha256 (atomic rename)")]
    ESC["escape_server strategy: policy<br/>(proposed, spec 008 D-31)<br/>loads the file only in CHARGED (008-R16)"]
  end

  subgraph K3S["Local K3s (Terraform local module)"]
    MQ["Mosquitto"]
    ING["ingestion<br/>schema check · dedup by event_id"]
    RAW[("MinIO<br/>stuck-raw/")]
    IDX[("DynamoDB Local<br/>stuck_events · approvals")]
    LLM["LLM agent (optional, spec 009c)<br/>complaint → trap as validated JSON"]
    GEN["trap generator Job"]
    TRAPS[("MinIO traps/<br/>train · held out (sha256 split)")]
    JOB["Training Job (owner)<br/>Gymnasium + Stable-Baselines3"]
    TWIN["digital twin Job (D-33)<br/>2D evaluation on held-out traps"]
    DASH["approval dashboard<br/>human approval, pass only"]
    W[("MinIO policies/approved/<br/>anonymous read · ETag")]
  end

  subgraph AWS["Same design on AWS (future aws module, not deployed)"]
    A1["IoT Core"]
    A2["S3"]
    A3["DynamoDB"]
    A4["EKS Jobs"]
    A5["Bedrock"]
  end

  USER(["user complaint<br/>(CLI or HTTP)"])

  STK --> SYNC
  SYNC --> LOG
  LOG -->|"in CHARGED<br/>MQTT QoS 1, removed after PUBACK"| MQ --> ING
  ING --> RAW
  ING --> IDX
  USER -.-> LLM
  LLM -.-> TRAPS
  RAW --> GEN --> TRAPS --> JOB --> TWIN --> DASH --> W
  W -->|"in CHARGED: GET with If-None-Match<br/>200 new weights or 304"| SYNC
  SYNC -->|"file drop (D-32)"| PFILE --> ESC

  MQ ~~~ A1
  RAW ~~~ A2
  IDX ~~~ A3
  JOB ~~~ A4
  LLM ~~~ A5

  classDef added fill:#E1F5EE,stroke:#0F6E56,color:#04342C
  classDef optional fill:#FFFFFF,stroke:#0F6E56,stroke-dasharray:4 3,color:#04342C
  classDef aws fill:#F1EFE8,stroke:#888780,color:#2C2C2A
  class STK,SYNC,ESC,MQ,ING,GEN,JOB,TWIN,DASH added
  class LLM optional
  class A1,A2,A3,A4,A5 aws
```

## 5. Flow: normal offload path

Timestamp echo: the photo header goes through the detector and comes back, and the robot measures the age with its own clock.

```mermaid
sequenceDiagram
  autonumber
  participant CAM as Camera (vision_node)
  participant THR as image_throttle
  participant DC as detector_cloud (K3s)
  participant DL as detector_local
  participant SEL as detection_selector
  participant PROJ as projector
  participant SEM as semantic segmentation

  CAM->>THR: /camera (stamp = t0)
  CAM->>DL: /camera (stamp = t0)
  Note over CAM,PROJ: /camera_depth (t0) stays in the projector cache
  THR->>DC: compressed RGB (stamp = t0)
  DL-->>SEL: detections/local (header.stamp = t0)
  Note over SEL: state CLOSED: local response ignored
  DC->>SEL: detections/cloud (header.stamp = t0, echo)
  Note over SEL: age = now − t0 ≤ max_age_s<br/>t0 > watermark → forwards<br/>watermark = t0
  SEL->>PROJ: /myRobot/perception/detections (t0)
  Note over PROJ: depth from cache at t0<br/>TF queried at t0
  PROJ->>SEM: /detections_markers (position on the map)
```

## 6. Flow: circuit breaker states

Hysteresis: opening threshold (1.5 s) different from the closing one (0.5 s held for 3 s).

```mermaid
stateDiagram-v2
  direction LR
  [*] --> CLOSED: offload on
  CLOSED --> OPEN: no cloud response<br/>with age ≤ 0.67 s for 1.5 s<br/>(Notification WARN)
  OPEN --> HALF_OPEN: cloud response<br/>with age ≤ 0.5 s
  HALF_OPEN --> OPEN: cloud response<br/>with age > 0.5 s
  HALF_OPEN --> CLOSED: 3 s in a row with<br/>responses ≤ 0.5 s<br/>(Notification INFO)

  note right of CLOSED: forwards the cloud
  note right of OPEN: forwards the local<br/>images keep going up (probe)
  note right of HALF_OPEN: forwards the local<br/>while the cloud proves stability
```

## 7. Flow: selector decision per message

Filter order: active source, age, watermark. The 10 Hz timer detects cloud silence.

```mermaid
flowchart TB
  IN(["Detection2DArray arrives<br/>(cloud or local)"]) --> CLD{"From the cloud?"}
  CLD -->|yes| HEALTH["Update cloud health:<br/>cloud_age = now − header.stamp"]
  CLD -->|no| SOURCE
  HEALTH --> TRANS["Evaluate circuit breaker transitions<br/>(state table)"]
  TRANS --> SOURCE{"Is the source the one of the current state?<br/>CLOSED → cloud<br/>OPEN or HALF_OPEN → local"}
  SOURCE -->|no| DROP0(["Ignore<br/>(inactive source)"])
  SOURCE -->|yes| AGE{"now − header.stamp<br/>≤ max_age_s?"}
  AGE -->|no| DROP1(["Drop<br/>dropped_stale += 1"])
  AGE -->|yes| MARK{"header.stamp ><br/>watermark?"}
  MARK -->|no| DROP2(["Drop<br/>dropped_watermark += 1"])
  MARK -->|yes| PUB["Publish on<br/>/myRobot/perception/detections"]
  PUB --> UPD(["watermark = header.stamp"])

  TICK(["10 Hz timer"]) --> SIL{"CLOSED and no cloud response<br/>with age ≤ 0.67 s for 1.5 s?"}
  SIL -->|yes| OPENS(["Change to OPEN<br/>Notification WARN"])
  SIL -->|no| STAT(["Publish OffloadStatus at 1 Hz"])
```

## 8. Flow: failure and recovery

The test that kills the Pod (`tools/chaos/kill_detector.sh`): circuit opening, fallback to the local detector, late responses dropped by age and duplicates dropped by the watermark. The manifest has a `readinessProbe` (marker file written after configure and activate; the Jazzy run predates it), and the selector still decides when the cloud is healthy again (HALF_OPEN, then CLOSED after `stable_window_s`). Measured once locally on Jazzy (`deploy/measurements/local-offload-chaos.md`): time to OPEN 1.47 to 2.52 s, so 009a-R15 (2.0 s) is not met in one of five kills.

```mermaid
sequenceDiagram
  autonumber
  participant K8S as Kubernetes
  participant DC as detector_cloud
  participant SEL as detection_selector
  participant DL as detector_local
  participant HMI as interface

  Note over SEL: CLOSED, forwarding the cloud
  K8S-xDC: Pod deleted (failure test, tools/chaos/kill_detector.sh)
  Note over SEL: cloud silence
  SEL->>SEL: no healthy response for open_threshold_s 1.5 s → OPEN
  Note over SEL: measured 1.47 to 2.52 s (R15 bound 2.0 s: one of 5 kills over it, 009a-R15 not met)
  SEL->>HMI: Notification WARN CLOUD_DETECTOR_DOWN
  DL->>SEL: detections/local (hot standby, forwarded from OPEN on)
  Note over SEL: the robot keeps cleaning<br/>orchestrator mode must not change (not verified in the local run)
  K8S->>DC: Deployment recreates the Pod (about 32 s, the manifest has a readinessProbe and the Jazzy run had none)
  DC->>SEL: late responses about old photos
  Note over SEL: age > max_age_s → dropped_stale
  DC->>SEL: response with age ≤ close_threshold_s 0.5 s
  SEL->>SEL: OPEN → HALF_OPEN
  DC->>SEL: every response ≤ 0.5 s for stable_window_s 3 s
  SEL->>SEL: HALF_OPEN → CLOSED (measured 2.4 to 3.0 s after the Pod was ready)
  SEL->>HMI: Notification INFO CLOUD_DETECTOR_RECOVERED
  DC->>SEL: response about a photo already covered by the local one
  Note over SEL: stamp ≤ watermark → dropped_watermark<br/>(no duplicate on the map)
```

## 9. Flow: dock synchronization (spec 009b)

`cloud_sync` is on `main`; the `escape_server` side of this flow is not (T812, PR #77), and no end-to-end run is recorded here.

Only in CHARGED. Spooled stuck events go up over MQTT QoS 1 (removed after PUBACK) and weights come down with If-None-Match (304 when nothing changed); the new pair is renamed into `policy_path` and `escape_server` loads it itself (008-R16, D-32). Source: `docs/diagrams/f5-dock-sync.mmd`.

```mermaid
sequenceDiagram
  autonumber
  participant BEH as behaviour_server (IA368II)
  participant SYNC as cloud_sync (spec 009b)
  participant MQ as Mosquitto (K3s)
  participant W as MinIO (policies/approved)
  participant FS as policy_path (file)
  participant ESC as escape_server (strategy policy, proposed D-31)

  BEH->>SYNC: /myRobot/behaviour/mode = CHARGED
  Note over SYNC: network only in CHARGED (009b-R04)<br/>attempt on entering CHARGED, then every sync_period_s
  loop each spooled stuck event, in order
    SYNC->>MQ: publish vacuum/robot_id/stuck/v1 (MQTT QoS 1)
    MQ-->>SYNC: PUBACK
    Note over SYNC: record removed from the spool only after PUBACK
  end
  SYNC->>W: GET escape_policy.json with If-None-Match: stored ETag
  alt weights unchanged
    W-->>SYNC: 304 Not Modified
  else new approved weights
    W-->>SYNC: 200 + weights + new ETag
    SYNC->>W: GET escape_policy.json.sha256
    Note over SYNC: sha256 and format checked
    SYNC->>FS: atomic rename: weights, then sidecar, store ETag
  end
  Note over ESC: load gate (008-R16): in CHARGED, no goal running,<br/>every policy_check_period_s
  ESC->>FS: read file + sidecar, reload only on a new sha256
  Note over ESC: a rejected file keeps the loaded weights (D-32: no reload service)
  Note over BEH,ESC: if the network fails: spool kept, one WARN CLOUD_SYNC_FAILED per CHARGED episode,<br/>next period or next docking tries again, the robot never waits for the cloud to clean
```

## 10. Lifecycle managers and node classification (spec 005, D-26)

Three managers of our own (core, nav, optional) plus the unchanged IA368II one. With `with_sequencer:=true` the plain
`lifecycle_sequencer` starts the managers that have nodes in order (core, then nav with `nav:=true`; the optional
manager is launched only with `cloud:=true`, for `cloud_sync`) and shuts the started ones down in reverse with `stop_guard` last; by default
the core and nav managers autostart on their own. Which nodes are lifecycle or plain, and why:
`docs/lifecycle-managers.md`. Source: `docs/diagrams/lifecycle-managers.mmd`.

```mermaid
flowchart TB
  classDef plain fill:#fff3cd,stroke:#b58900,color:#000
  classDef life fill:#d4edda,stroke:#2e7d32,color:#000
  classDef planned fill:#eeeeee,stroke:#777,color:#555
  classDef third fill:#eeeeee,stroke:#777,color:#000,stroke-dasharray: 4 3

  LAUNCH(["skeleton.launch.py<br/>with_sequencer:=true: the sequencer starts the managers<br/>default false: core autostarts, nav (nav:=true) autostarts on its own, no order"])

  subgraph PLAIN["Plain nodes (no state for a manager to control, D-26)"]
    SEQ["lifecycle_sequencer<br/>opt-in: with_sequencer (default false)<br/>skips managers without nodes, grace poll 5 s,<br/>resends once only if no node is in transition,<br/>worst case 2 x (30 + 5) = 70 s per manager"]:::plain
    MUX["twist_mux · wheel bridge (stock or vacuum_sim_bridge) · teleop<br/>map_tf_static (map_tf:=true)"]:::third
  end

  subgraph IA["IA368II lifecycle_manager (unchanged, own config)"]
    BEH["behaviour_server · myrobot · servers"]:::life
  end

  subgraph CORE["1. lifecycle_manager_core · bond_timeout 0.0"]
    SG["stop_guard (first)"]:::life
    ACT["coverage_server · escape_server · stuck_detector<br/>stub or real (real_coverage, real_nodes), same names"]:::life
    SUP["supervisor (last)"]:::life
  end

  subgraph NAV["2. lifecycle_manager_nav · autostart false · bond_timeout 0.0 · only with nav:=true"]
    PL["planner_server"]:::life
    CT["controller_server<br/>publishes on mux/nav"]:::life
    BT["bt_navigator"]:::life
  end

  subgraph OPT["3. lifecycle_manager_optional · launched by the skeleton only with cloud:=true (an empty node list aborts)"]
    MQ["cloud_sync (spec 009b)<br/>only with cloud:=true"]:::life
  end

  subgraph NOMGR["Lifecycle nodes outside the skeleton managers"]
    MAPN["room_segmenter · exploration_server<br/>own launch with autostart, not yet in lifecycle_core.yaml (T316)"]:::life
    DET["detection chain (detection.launch.py)<br/>its own lifecycle_manager_optional, autostart true<br/>(same name as 3: never both with nodes)"]:::life
  end

  LAUNCH --> MUX
  LAUNCH --> IA
  LAUNCH --> SEQ
  SEQ -- "1. startup, wait is_active" --> CORE
  CORE -- "2. then (nav:=true), wait is_active" --> NAV
  NAV -. "3. then, with cloud:=true" .-> OPT
  SG --> ACT --> SUP
  PL --> CT
  BT --> CT

  SEQ -. "shutdown: reverse order of the started managers<br/>nav, then core; stop_guard is the last to go down" .-> CORE
```

Rendered: `docs/diagrams/render/lifecycle-managers.svg`.

## 11. Built so far (integration branch, 2026-11-29)

Deployment view and the main sequences as built, with planned parts in grey. Sources and renders:

| Diagram | Source | Render |
|---|---|---|
| What runs where, by component | `docs/diagrams/built-so-far.mmd` | `docs/diagrams/render/built-so-far.svg` |
| Bring-up with the sequencer (skip, grace poll, resend rules) | `docs/diagrams/built-so-far-seq1-bringup.mmd` | `docs/diagrams/render/built-so-far-seq1-bringup.svg` |
| Mission cycle: EXPLORING (opt-in), COVERING through Nav2, dock request (off) | `docs/diagrams/built-so-far-seq2-mission.mmd` | `docs/diagrams/render/built-so-far-seq2-mission.svg` |
| Stuck and escape (stubs or real nodes) | `docs/diagrams/built-so-far-seq3-stuck.mmd` | `docs/diagrams/render/built-so-far-seq3-stuck.svg` |
| End of cleaning, docking, sync (sync planned) | `docs/diagrams/built-so-far-seq4-dock-sync.mmd` | `docs/diagrams/render/built-so-far-seq4-dock-sync.svg` |
| Ordered shutdown | `docs/diagrams/built-so-far-seq5-shutdown.mmd` | `docs/diagrams/render/built-so-far-seq5-shutdown.svg` |

These diagrams were not refreshed in this change: `built-so-far.mmd` and `built-so-far-seq4-dock-sync.mmd` still show the cloud sync as planned, although `cloud_sync` is on `main` (`cloud:=true`), and `built-so-far-tooling.mmd` may also lag behind the code.
