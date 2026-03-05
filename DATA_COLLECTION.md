## Your Role

You are building an **automated demonstration data collection pipeline** for the
[AI for Industry Challenge](https://github.com/intrinsic-dev/aic) (Intrinsic / Open Robotics).
The goal is to collect 500–1000 successful robot episodes from the Gazebo simulation
and store them in **LeRobot v3 format**, ready to train an ACT (Action Chunking with
Transformers) model.

**You have direct access to the full AIC repository on this machine. Read the source
before writing anything.** Every interface assumption — topic names, service names,
action schemas, entity names, config keys — must be verified from the actual source.

---

## Challenge Background (Read This for Context)

**The task:** A UR5e robot arm with a Robotiq Hand-E gripper starts each trial with a
cable connector already grasped. It must locate the port on a task board, align, and
insert the connector with sub-millimeter precision.

**Hardware available to the policy:**
- 3 wrist-mounted Basler cameras (RGB @ 20fps)
- Axia80 6-axis F/T sensor (force/torque)
- Joint state feedback (positions + velocities)

**At evaluation time:** No ground-truth poses. Policy must work from vision + F/T only.

**During development:** Launching with `ground_truth:=true` exposes the full TF tree
including ground-truth 6D poses of connectors and ports. The **CheatCode policy** uses
this to execute perfect insertions every time.

**Why we're collecting data:** We want to train an ACT model that works without
ground-truth poses. The CheatCode policy is the teacher. We record what it does, then
train ACT to imitate it from vision + F/T alone.

**Why ACT specifically:** Action Chunking with Transformers has been validated on
exactly this class of task (cable insertion). The Intrinsic team already ran the full
loop — CheatCode → `lerobot-record` → `lerobot-train` → ACT policy — and published the
result at `grkw/aic_act_policy` on HuggingFace. We are scaling that same pipeline.

**Why F/T matters:** Research on Haptic-ACT (Eljuri et al., 2025) shows that including
F/T in ACT observations improves success on delicate insertion tasks from ~50% to ~80%
(~60% relative improvement). Ensure F/T is included in training observations.

**Scoring priority (for context, not needed during collection):**
Task success rate → Precision → Efficiency → Safety (never violate force limits).

---

## Deployment Model: Stay in the Container Workflow

We do NOT build the AIC repo from source. We use the pre-built distrobox container
exactly as documented, with one flag change:

```bash
# Terminal 1 — environment (runs indefinitely, no 3-trial limit, no scoring):
distrobox enter -r aic_eval -- /entrypoint.sh ground_truth:=true start_aic_engine:=false

# Terminal 2 — data collection script:
distrobox enter -r aic_eval -- python data_collection/collect_episodes.py \
  --output ./aic_demos --episodes 1000
```

Running the collection script inside a second distrobox session is preferred because
it gives access to `lerobot_robot_aic`, `aic_interfaces`, and all pixi-managed packages
without any extra setup. distrobox supports multiple concurrent sessions.

**Why this works:** `entrypoint.sh` is a thin wrapper around
`ros2 launch aic_bringup aic_gz_bringup.launch.py [args]`. Passing
`start_aic_engine:=false` suppresses only the engine node. Gazebo, the UR5e robot,
all controllers, the ros_gz_bridge, and the full TF tree all continue running normally.

Read `docker/entrypoint.sh` first to confirm exactly what arguments it accepts and
what it actually launches. Do not assume — verify.

---

## Core Architecture: Bypass aic_engine

The `aic_engine` was designed for **evaluation**: 3-trial structure, model validation,
scoring, then exit. None of this is needed for data collection.

**With `start_aic_engine:=false`:**
- No 3-trial limit → loop as many episodes as needed with no restarts
- No scoring overhead
- No `aic_model` Lifecycle node required
- No success filtering (CheatCode never fails)
- No container restart logic

**What the engine does that we must replicate (only two things):**
1. **Spawn the connector** into Gazebo at the start of each trial (attached to gripper)
2. **Reset the scene** between trials (despawn connector, robot to home)

Both are straightforward Gazebo service calls. Read `aic_engine` source to find the
exact calls it makes — replicate those, nothing more.

---

## Read These Files First (Before Writing Any Code)

Work through these in order. Do not skip any.

```
docker/entrypoint.sh
  → What launch arguments it passes through.
  → Confirm start_aic_engine:=false leaves robot/controller/bridge intact.
  → Note any environment variables it sets (ROS_DOMAIN_ID, etc.).

aic_bringup/launch/aic_gz_bringup.launch.py
  → Every node that launches and under what conditions.
  → Confirm aic_controller, aic_adapter, ros_gz_bridge start with start_aic_engine:=false.
  → Identify what is NOT launched (the engine node only, ideally).

aic_engine/config/sample_config.yaml  (and any other configs in that directory)
  → All available connector types.
  → SDF/model paths for each connector.
  → Spawn pose for each connector (relative to gripper TF frame).
  → Port positions on the task board.
  → Any per-episode or per-connector parameters the engine uses.

aic_engine/aic_engine/  (the engine source — read all Python files)
  → The exact Gazebo service call used to spawn the connector (service name, message
    type, payload structure).
  → The exact service call used to despawn/reset.
  → Any ROS topics the engine publishes that aic_controller or aic_adapter might
    subscribe to (e.g. "current target port", "trial active", "connector pose").
  → We do NOT modify the engine — we only replicate its spawn/reset calls.

aic_controller/  (all source files)
  → Does it subscribe to any topic that only aic_engine publishes?
  → If yes: what topic, what message type, what does it do with it?
  → This is the primary dependency risk of bypassing the engine.

aic_adapter/  (all source files)
  → Same question: any subscription to engine-published topics?
  → aic_adapter handles sensor fusion — if it waits for a "trial start" signal
    from the engine before publishing synchronized observations, this is critical.

aic_gazebo/
  → Gazebo world name (required for all service paths: /world/{name}/create etc.)
  → Any custom Gazebo plugins registered here.

aic_description/
  → Entity names for task board, robot, connector in the Gazebo world.
  → URDF/SDF structure — confirm gripper TF frame name for connector spawn pose.

aic_example_policies/aic_example_policies/ros/CheatCode.py
  → Complete execution flow: which TF frames it reads, what controller commands
    it sends, how it detects that insertion is complete.
  → Does it block waiting for a /insert_cable action goal before executing?
    If yes, the engine normally provides that action server — without it, CheatCode
    will hang. See Q1 in the design questions section below.
  → Can its core insertion logic be called directly as a Python method without
    going through the ROS 2 action lifecycle?

aic_example_policies/aic_example_policies/ros/RunACT.py
  → What observation keys the trained ACT model at grkw/aic_act_policy expects.
  → These are the EXACT keys the LeRobot dataset must contain — no more, no less.
  → Note whether F/T is included (it should be — see Haptic-ACT note above).

aic_utils/lerobot_robot_aic/  (entire package — the most critical thing to read)
  → The custom LeRobot Robot class that bridges AIC ROS topics to the LeRobot API.
  → Read every source file and the README.
  → Exact observation keys it exposes: camera names, state vector contents, F/T key.
  → Exact action key name and its shape/units (joint positions? EE pose deltas?).
  → How to instantiate it in Python (config parameters, ROS context requirements).
  → Whether it handles timestamp synchronization across cameras + joints + F/T
    internally (it should — this is critical for ACT performance).
  → How to use it with lerobot-record (CLI command and/or Python API).

aic_interfaces/  (message, service, action .msg/.srv/.action files)
  → InsertCable.action: goal fields, feedback fields, result fields.
  → Any custom service types for spawning or resetting.

docs/scene_description.md
  → Gazebo world name (cross-reference with aic_gazebo/).
  → Entity names and TF frame names for all relevant objects.

docs/aic_interfaces.md
  → All ROS 2 topics, services, and actions with their types.
  → Cross-reference with what you found in the source.

docs/aic_controller.md
  → How the robot controller accepts motion commands.
  → Whether it accepts Cartesian pose targets, joint trajectories, or both.
  → Force safety thresholds (Axia80 enforcement — important for data quality).
```

---

## The Collection Script

### Files to Create

```
data_collection/
├── collect_episodes.py     ← main script (~150–200 lines)
└── config.yaml             ← collection parameters
```

### config.yaml

```yaml
target_episodes: 1000
output_dir: ./aic_demos
task_description: "Insert cable connector into port"

randomization:
  board_xy_std_m: 0.003        # ±3mm std on task board XY position
  board_z_std_m: 0.001         # ±1mm std on Z
  board_yaw_std_deg: 2.0       # ±2° std on yaw rotation
  lighting_presets: 8          # number of discrete lighting variants to cycle
  joint_noise_std_rad: 0.015   # optional: noise on robot home config

episode_timeout_sec: 30        # abort and retry if CheatCode takes too long
settle_pause_sec: 0.5          # physics settle time after reset
```

### Episode Loop (Pseudocode)

```
for episode_idx in range(target_episodes):

  1. SELECT CONNECTOR TYPE
     - Choose type with fewest episodes so far (balance distribution)
     - Types and spawn params from aic_engine/config/
     - Track counts in checkpoint: {connector_a: 247, connector_b: 253, ...}

  2. RANDOMIZE SCENE
     a. Perturb task board pose (most important for visual diversity):
        - Sample offset: dx~N(0, 0.003m), dy~N(0, 0.003m), dz~N(0, 0.001m)
        - Sample yaw noise: ~N(0, 2°)
        - Apply via Gazebo set_pose service: /world/{world_name}/set_pose
        - CheatCode adapts automatically — it re-reads /tf each episode
     b. Set lighting preset:
        - Cycle through ~8 discrete presets (vary ambient intensity 0.3–0.8,
          sun direction ±30°)
        - Use Gazebo light service or world property API
     c. [Optional] Robot home joint noise:
        - Add ±0.015 rad to each joint of the home configuration
        - Creates small camera viewpoint diversity during approach

  3. SPAWN CONNECTOR
     - Call Gazebo spawn service (replicate aic_engine's exact call)
     - Attach connector SDF at gripper TF frame + spawn offset from config
     - Wait for spawn confirmation before proceeding

  4. START RECORDING
     - lerobot_robot_aic Python API: begin episode capture
     - All 3 cameras + joints + F/T + actions start buffering at 20fps
     - Timestamp synchronization handled by lerobot_robot_aic

  5. RUN CHEATCODE
     - Execute CheatCode insertion logic for this connector type and port
     - Block until insertion complete (policy signals done or timeout)
     - If timeout exceeded: stop recording, despawn, go to step 1 (retry)
       Log the timeout — should be very rare with CheatCode

  6. SAVE EPISODE
     - Always save (CheatCode succeeds ~100% of the time)
     - Metadata to attach to episode:
       {
         episode_idx, connector_type, 
         board_offset: [dx, dy, dz, dyaw],
         lighting_preset: int,
         duration_sec: float,
         timestamp: ISO string
       }
     - Metadata goes into episodes.jsonl — NOT into observation.state

  7. CLEANUP
     - Despawn connector entity from Gazebo (exact reverse of step 3)
     - Send robot to home joint configuration via controller
     - Wait settle_pause_sec for physics to stabilize

  8. CHECKPOINT
     - Write/update progress.json:
       {
         episodes_collected: int,
         per_connector_counts: {type_a: N, type_b: N, ...},
         total_timeouts: int,
         last_episode_timestamp: ISO string,
         dataset_path: str
       }
     - On next startup with --resume: read this file and continue from
       episodes_collected, skipping re-initialization of existing episodes
```

### Command Interface

```bash
# Full run
distrobox enter -r aic_eval -- python data_collection/collect_episodes.py \
  --output ./aic_demos \
  --episodes 1000

# Resume after crash
distrobox enter -r aic_eval -- python data_collection/collect_episodes.py \
  --output ./aic_demos \
  --episodes 1000 \
  --resume

# Smoke test
distrobox enter -r aic_eval -- python data_collection/collect_episodes.py \
  --output ./test_demos \
  --episodes 3
```

---

## Key Design Questions (Resolve from Source Before Coding)

These are the five open questions that only the source code can answer.
Do not assume — read and find.

**Q1: Does CheatCode require the /insert_cable action server?**

CheatCode is written as an `aic_model` policy. In normal operation, `aic_engine`
provides the `/insert_cable` action server and sends a goal to trigger each insertion.
Without the engine, this server doesn't exist and CheatCode will block indefinitely.

Solutions in order of preference:
- **A. Call CheatCode's insertion method directly** — if `insert_cable()` is cleanly
  separable from the action lifecycle, instantiate CheatCode as a plain Python object
  and call the method. Cleanest approach, no extra ROS infrastructure.
- **B. Write a minimal one-shot action server** (~10 lines) that sends a single goal
  to CheatCode and awaits the result. Triggers one insertion per call. Non-invasive.
- **C. Use the aic_model Lifecycle node as-is** with a stub action client in the
  collector script. More boilerplate but requires zero changes to CheatCode.

Read CheatCode.py to determine which is cleanest.

**Q2: Does aic_controller or aic_adapter subscribe to engine-published topics?**

If either node needs a "current target port" topic, a "trial active" boolean, or any
other signal that only `aic_engine` publishes, it will misbehave with
`start_aic_engine:=false`. Check both packages' source. If a dependency exists,
write a minimal stub publisher (5–10 lines) that provides the topic with a
constant or configurable value.

**Q3: What are the exact Gazebo service names, message types, and payload structure
for spawn, despawn, and set_pose?**

Find these in aic_engine's source code — it already makes these calls. Common
ros_gz_bridge service patterns:
- Spawn:    `/world/{name}/create`
- Despawn:  `/world/{name}/remove`
- Set pose: `/world/{name}/set_pose`
- Reset:    `/world/{name}/control`

Verify which are bridged to ROS 2 vs available only via gz-transport. If only
gz-transport, use subprocess calls to `gz service` CLI.

**Q4: How to control lerobot-record episode lifecycle from Python?**

Check `lerobot/scripts/record.py` (in the pixi environment) and the lerobot_robot_aic
Robot class. Look for a Python API exposing:
  `start_episode()`, `end_episode()`, `save_episode()`, `discard_episode()`
or equivalent. If no clean Python API: check whether `lerobot-record --num-episodes 1`
+ subprocess loop is viable, or if there's a `RecordingHelper` / `DataCollector` class.
The lerobot_robot_aic README may document the intended usage pattern.

**Q5: What is the Gazebo world name?**

All Gazebo service paths are `/world/{world_name}/...`. Find the world name in
`aic_description/` world SDF file or in the `aic_bringup` launch file. Also check
`aic_gazebo/` for world configurations.

---

## What NOT to Do

- **Do not build from source.** Use the distrobox container with
  `start_aic_engine:=false`. This is a one-argument change from the documented workflow.

- **Do not modify aic_engine.** Don't patch it or use it in a modified form.
  The goal is to not use it at all. If something it provides is genuinely needed,
  replicate only that specific call.

- **Do not use the aic_model / Lifecycle node framework** unless Q1 forces you to.
  CheatCode is designed to run through the lifecycle framework, but its core logic
  (read TF → plan → execute insertion) can likely be called directly as a Python
  method. Avoid the ROS 2 lifecycle overhead where possible.

- **Do not rebuild the recorder or data format.** `lerobot_robot_aic` + lerobot
  already handle timestamp synchronization across all modalities, image encoding to
  MP4, Parquet writing for tabular data, and full LeRobot v3 format compliance. Use
  them. Timestamp alignment is especially critical — sub-frame misalignment between
  camera images and state/action data degrades ACT policy performance significantly.

- **Do not include ground-truth poses in training observations.** When
  `ground_truth:=true`, `/tf` exposes the 6D pose of the connector and port. These
  are unavailable at evaluation time and must NOT appear in `observation.state` or
  any key the ACT model trains on. Store them as episode metadata in `episodes.jsonl`
  for debugging purposes — they are useful for verifying the oracle is working — but
  they must be invisible to the model during training.

- **Do not skip the smoke test.** 1000 episodes of black camera frames or
  misaligned timestamps is a ~10-hour waste. Run 3 episodes and verify first.

---

## Output: LeRobot v3 Dataset

Must be directly consumable by `lerobot-train` without any post-processing:

```
aic_demos/
├── data/
│   └── chunk-000/
│       ├── episode_000000.parquet   ← joints, F/T, EE pose, actions, timestamps
│       ├── episode_000001.parquet
│       └── ...
├── videos/
│   └── chunk-000/
│       ├── observation.images.{cam_key_1}/
│       │   ├── episode_000000.mp4
│       │   └── ...
│       ├── observation.images.{cam_key_2}/
│       │   └── ...
│       └── observation.images.{cam_key_3}/
│           └── ...
└── meta/
    ├── info.json       ← feature schema, fps=20, robot_type, chunk_size
    ├── episodes.jsonl  ← per-episode metadata including randomization params
    └── stats.json      ← mean/std/min/max per feature (needed for ACT normalization)
```

**Expected Parquet schema per timestep** (verify exact keys from `lerobot_robot_aic`
and `RunACT.py` — these are estimates based on the hardware, not guarantees):

```
observation.state         → [q1..q6, qd1..qd6]          12 floats (joints pos+vel)
observation.force_torque  → [fx, fy, fz, tx, ty, tz]    6 floats (Axia80, critical!)
observation.images.{cam1} → H×W×3 encoded as MP4 frame  20fps
observation.images.{cam2} → H×W×3
observation.images.{cam3} → H×W×3
action                    → target pose or joint cmds    check aic_controller docs
timestamp                 → float (seconds)
frame_index               → int
episode_index             → int
```

Camera key names and action format come from `lerobot_robot_aic` — use what it
defines, as they must exactly match what `RunACT.py` expects at inference time.

**Storage estimate:** 1000 episodes × 3 cameras × ~200 frames × H.264 @ ~500kbps
≈ 3–6 GB for video. Parquet tabular data adds ~200 MB. Budget ~10 GB total.

**After collection, compute normalization statistics:**
```bash
pixi run python -c "
from lerobot.datasets.lerobot_dataset import LeRobotDataset
ds = LeRobotDataset('local/aic_demos', root='./aic_demos')
ds.compute_stats()  # writes stats.json, required for ACT training
"
```
(Check lerobot API — `compute_stats()` may be called differently in v3.)

**Train command** (should work without any dataset modification):
```bash
pixi run lerobot-train \
  --policy=act \
  --dataset.repo_id=local/aic_demos \
  --dataset.root=./aic_demos
```

---

## Connector Type Balancing

Read `aic_engine/config/` to identify all connector types in the challenge.
Balance the dataset equally across them:

- Track per-type episode counts in `progress.json`
- Each episode: select the connector type with the fewest collected episodes
- This ensures ACT generalizes across all connector types, not just the
  most common one
- A 1000-episode dataset with N connector types gives 1000/N episodes per type

If one connector type has a lower success rate (e.g. a tighter tolerance), it
will naturally accumulate more retry attempts. The checkpoint tracks attempts
separately from saves so you can diagnose this.

---

## Implementation Order

Follow this sequence to avoid debugging a complex system all at once:

1. **Read all source files listed above.** Resolve all 5 design questions.
   Do not write a single line of collection code until this is done.

2. **Verify the environment starts correctly without the engine:**
   ```bash
   distrobox enter -r aic_eval -- /entrypoint.sh ground_truth:=true start_aic_engine:=false
   # In another terminal:
   distrobox enter -r aic_eval -- ros2 topic list
   # Confirm /joint_states, /tf, camera topics, F/T topic are all present
   ```

3. **Implement and test spawn/despawn in isolation:**
   Write a minimal test script that spawns a connector, waits 2 seconds, despawns it.
   Confirm visually in Gazebo (or via entity list service) before integrating.

4. **Implement and test a single CheatCode execution:**
   Trigger one insertion (resolving Q1 as needed), confirm it completes successfully.

5. **Implement and test a single recorded episode:**
   Spawn → start recording → CheatCode → save → despawn → load the saved episode
   and run the smoke test validation below. Fix any issues here.

6. **Build the outer loop** around the single-episode test:
   Add episode counter, connector selection, randomization, checkpointing.

7. **Run a 20-episode validation run.** Check data quality (see smoke test).

8. **Scale to 500–1000 episodes.**

---

## Smoke Test (Run After Step 5, Before Step 8)

```bash
# Step 1: start environment
distrobox enter -r aic_eval -- /entrypoint.sh ground_truth:=true start_aic_engine:=false

# Step 2: collect 3 test episodes
distrobox enter -r aic_eval -- python data_collection/collect_episodes.py \
  --output ./test_demos --episodes 3

# Step 3: validate
distrobox enter -r aic_eval -- python - <<'EOF'
from lerobot.datasets.lerobot_dataset import LeRobotDataset
import torch

ds = LeRobotDataset("local/test_demos", root="./test_demos")
sample = ds[0]

print("=== Dataset keys ===")
print(list(sample.keys()))

print("\n=== Shapes ===")
for k, v in sample.items():
    if hasattr(v, 'shape'):
        print(f"  {k}: {v.shape}")

# Critical checks
img_key = [k for k in sample if "images" in k][0]
assert not torch.all(sample[img_key] == 0), \
    f"BLACK FRAMES in {img_key} — GPU/EGL rendering not working"

ft_key = [k for k in sample if "force" in k or "torque" in k or "wrench" in k]
if ft_key:
    print(f"\nF/T present: {ft_key[0]}, shape: {sample[ft_key[0]].shape}")
else:
    print("\nWARNING: No F/T key found — check lerobot_robot_aic config")

print(f"\nEpisodes in dataset: {ds.num_episodes}")
print(f"Frames per episode: {[ds.episode_data_index['to'][i] - ds.episode_data_index['from'][i] for i in range(ds.num_episodes)]}")
# Episodes should have different lengths (not all identical) if randomization works

print("\n✓ Smoke test passed")
EOF
```

**Failure modes to fix before scaling:**
- Black camera frames → GPU not available or EGL not configured. Check NVIDIA driver
  and that `--headless-rendering` or display is set correctly in the container.
- All episodes identical length → recording start/stop timing may be wrong.
- F/T key missing → check `lerobot_robot_aic` config, ensure wrench topic is included.
- Timestamps misaligned → sub-frame jitter between modalities; check sync logic in
  `lerobot_robot_aic`. This silently degrades ACT performance.
- Dataset fails to load → LeRobot v3 format issue; check `info.json` and `stats.json`.

---

## Summary

```
What already exists (do not rebuild):
  distrobox container      ← full environment, pre-built
  CheatCode.py             ← 100% success oracle policy
  lerobot_robot_aic        ← LeRobot Robot wrapper for AIC ROS topics
  lerobot-record/train     ← episode recorder + ACT trainer

What to build:
  collect_episodes.py      ← ~150–200 lines
    loop:
      select_connector() → randomize_scene() → spawn() →
      record() → cheatcode() → save() → cleanup() → checkpoint()

How to run:
  Terminal 1: distrobox enter -r aic_eval -- /entrypoint.sh \
                ground_truth:=true start_aic_engine:=false
  Terminal 2: distrobox enter -r aic_eval -- python collect_episodes.py \
                --output ./aic_demos --episodes 1000

End result:
  ./aic_demos/   ← valid LeRobot v3 dataset, directly usable with lerobot-train
```