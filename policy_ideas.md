# AI for Industry Challenge (AIC) — Deep Analysis & Policy Strategy

> **Compiled:** March 2026 | Based on intrinsic-dev/aic GitHub repo + official challenge docs

---

## 1. Challenge Overview

The **AI for Industry Challenge** is a competition hosted by [Intrinsic](https://www.intrinsic.ai) (an Alphabet company) and Open Robotics, with a **$180,000 prize pool**. The core problem is one of manufacturing's most persistent open challenges: **autonomous cable/connector insertion** into a server tray assembly workcell.

The challenge officially launched March 2, 2026 and runs through August 2026.

---

## 2. The Task

### What the robot must do

Insert multiple flexible cable connectors (e.g., NIC card connectors, data cables) into their corresponding ports on a **task board**. The task board represents a simplified server tray with various connector types and port configurations.

The robot:
- **Starts** with the cable connector already grasped in its gripper (the gripper-attached cable spawns at trial start)
- **Must visually locate** the target port on the task board
- **Approaches and aligns** the connector with the port
- **Inserts** the connector with appropriate force — not too hard (penalty), not too loose (failure)
- **Signals completion** via a ROS action result
- Runs **3 successive trials** per evaluation episode

### Why this is hard

1. **Sub-mm precision required** — connectors have tight tolerances; a few millimeters of misalignment causes failure
2. **Flexible cable physics** — deformable objects are notoriously hard to model in simulation, creating a large sim-to-real gap
3. **Contact-rich insertion** — the final insertion phase involves complex contact dynamics (jamming, friction, compliance)
4. **Generalization** — policies must handle **different connector types and port configurations**, including potentially unseen ones
5. **Occlusion** — the wrist camera view gets occluded by the connector itself during insertion

---

## 3. Hardware Stack

| Component | Specification |
|---|---|
| **Robot Arm** | Universal Robots UR5e (6-DOF collaborative arm) |
| **Gripper** | Robotiq Hand-E (parallel gripper) |
| **Force-Torque** | Axia80 F/T sensor (wrist-mounted) |
| **Vision** | 3× wrist-mounted Basler cameras (RGB, 20fps uncompressed) |
| **Sim** | Gazebo (evaluation), any simulator allowed for training |

---

## 4. Sensors / Inputs Available to Your Policy

| Input | Details |
|---|---|
| `joint_states` | 6 joint positions + velocities |
| `wrench` (F/T) | 3D force + 3D torque from Axia80 at wrist |
| `camera/image_raw` × 3 | RGB images from 3 wrist cameras @ 20fps |
| `tf` frames | Robot kinematics frames |
| *(dev only)* ground-truth poses | Available during development, **removed at eval time** |

---

## 5. Policy Outputs

| Output | Details |
|---|---|
| **Pose reference** | Target Cartesian pose for end-effector (via `/aic_controller`) |
| **Joint reference** | Target joint configuration |
| **Gripper command** | Open/close signal |
| **Task-completion signal** | Boolean flag sent as action result to `/insert_cable` |

---

## 6. Scoring System

Scoring is **fully automated** and combines 5 dimensions:

### 6.1 Model Validity (Gate)
Submission must load without errors and produce valid commands. If this fails, no score is assigned — this is a pass/fail gate.

### 6.2 Task Success (Binary, per insertion)
A binary metric per successful cable insertion. This is the primary metric — getting a connector seated is the key score driver in early optimization.

### 6.3 Precision
How closely the connector seats relative to the exact target pose. Sub-millimeter accuracy earns higher precision scores. This rewards policies that go beyond "good enough" insertion.

### 6.4 Safety (Penalty)
**Penalties** are applied for:
- Any **collisions** between robot links and environment
- **Excessive forces** on connectors or cables (the Axia80 is the enforcement mechanism)

This is critical: brute-force pushing that damages connectors is penalized. The Axia80's high-bandwidth force data must feed into your insertion strategy.

### 6.5 Efficiency (Cycle Time)
The total time to complete all insertions in a trial. Faster, cleaner solutions score higher — this rewards directness over search-and-retry strategies.

### Phase 2 (Real Robot) — Bonus Criteria
In the final phase, human judges add bonus/penalty points based on:
- **Innovation** — novelty of approach
- **Technical soundness** — engineering quality
- **Scalability** — generalization potential to new parts

---

## 7. Competition Phases

| Phase | Deadline | What Happens |
|---|---|---|
| **Qualification** | by June 30, 2026 | Train in sim (any simulator), submit Gazebo-evaluated container. Top 30 advance. |
| **Phase 1** | by July 31, 2026 | Top 30 get Intrinsic Flowstate + Intrinsic Vision Model access. Build complete solution. Top 10 advance. |
| **Phase 2** | by Aug 31, 2026 | Top 10 deploy remotely to real UR5e at Intrinsic HQ. Winners announced. |

---

## 8. Key Constraints & Rules

- Final submission must be a **Docker container** running a **ROS 2 Lifecycle node** named `aic_model`
- Node responds to the `/insert_cable` action and outputs pose/joint commands
- **No tactile sensors** — hardware is fixed to what's listed above
- Ground-truth poses **not available** during official evaluation (vision-only perception at eval time)
- Participants free to use **any training methodology**: RL, IL, classical control, sim-to-sim, teleoperation data — all valid as long as the final ROS node interface is respected
- You can train in Isaac Sim, MuJoCo, or any other simulator

---

## 9. Policy Ideas

The following strategies are organized from classical robotics to modern ML approaches, with increasing complexity and data requirements. Given the scoring structure, the ideal strategy optimizes: **success rate first, then precision and cycle time, while never sacrificing safety**.

---

### Strategy 1: Classical — Pose Estimation + IK + Admittance-Controlled Insertion

**The idea:** Treat this as a structured perception + motion planning problem. Use the 3 cameras for multi-view pose estimation of the port, plan a Cartesian approach trajectory, then switch to admittance control for the insertion phase.

**Pipeline:**
1. **Pose estimation** — Detect the port/connector using one of:
   - `FoundPose` / `MegaPose` (CAD-model-based 6D pose estimation, zero-shot from CAD)
   - `DOPE` (Deep Object Pose Estimation) fine-tuned on task board assets
   - ArUco/AprilTag markers added to task board (if rules allow)
2. **Motion planning** — Use `MoveIt2` with the UR5e URDF to plan a collision-free approach trajectory to a pre-insertion pose ~5cm above the port
3. **Admittance control for insertion** — Once the connector touches the port surround:
   - Switch to admittance (force-following) control mode
   - Implement a **spiral search pattern** in XY around the estimated port center
   - Monitor F/T: high lateral force → stop lateral, increase compliance; drop in Z force → insertion achieved
   - Limit maximum insertion force (tuned to stay below safety penalty threshold)
4. **Completion detection** — Monitor Z-position relative to expected insertion depth + force signature drop

**Data needed:**
- CAD models of connectors and task board ports (provided in toolkit)
- Camera calibration data (intrinsics + extrinsics for the 3 wrist cameras)
- F/T thresholds calibrated from sim experiments

**Algorithms/libraries:**
- `MegaPose` or `FoundPose` for zero-shot pose estimation from CAD
- `MoveIt2` for motion planning
- Custom admittance controller (UR5e supports this natively via its built-in F/T control)
- `OpenCV` for camera preprocessing

**Strengths:**
- Interpretable and debuggable
- No training data required
- Deterministic behavior
- Force safety is built-in to the admittance controller

**Weaknesses:**
- Pose estimation accuracy depends heavily on lighting, occlusion, and camera calibration
- Spiral search is slow (hurts cycle time score)
- Hard to generalize to unseen connector types without re-engineering the pose estimator

**Literature:** Classic approach well-studied for peg-in-hole; see Nevrinovsky et al. (2024), *Bridging the Sim-to-Real Gap with Dynamic Compliance Tuning for Industrial Insertion* (RL + impedance control for 84% real-world success), and traditional admittance control literature (Hogan 1985, Villani & De Schutter 2016).

---

### Strategy 2: Classical — Visual Servoing + Force Control

**The idea:** Use the wrist cameras in a closed-loop visual servoing control law to continuously drive the end-effector toward the port, then switch to a force-guided insertion.

**Pipeline:**
1. **Feature extraction** — Extract visual features from the 3 cameras:
   - Port boundary / keypoints from edge detection or learned detectors
   - Use PBVS (Position-Based Visual Servoing) with estimated 3D pose, or IBVS (Image-Based Visual Servoing) directly in pixel space
2. **Servoing law** — Compute velocity commands to minimize image feature error
3. **Contact detection** — Switch to force control when F/T readings cross a contact threshold
4. **Insertion** — Force-controlled linear descent with compliance to absorb alignment errors

**Data needed:**
- None (purely reactive) or minimal for feature detector fine-tuning

**Algorithms:**
- `ViSP` library (dedicated visual servoing framework for ROS)
- `PBVS` with `FoundPose`-estimated 3D pose
- F/T-based contact state machine

**Strengths:**
- Robust to calibration errors (image-based feedback corrects drift)
- Faster than planning-based approaches once converged
- Inherently closed-loop

**Weaknesses:**
- Can struggle with occlusion during approach (wrist cameras occlude port near contact)
- Requires careful tuning of servoing gains to avoid oscillation
- Difficult to ensure safety margins with pure velocity control

---

### Strategy 3: Hybrid Classical — Coarse/Fine Decomposition with RRT + Admittance

**The idea:** Decompose the task into coarse (global path planning) and fine (local force-reactive) phases — the classic industrial assembly decomposition.

**Phases:**
1. **Coarse phase:** Vision-estimated port pose → MoveIt2 RRT* plan to pre-insertion waypoint (5cm above port, well-aligned)
2. **Fine phase:** Compliant linear descent with spring-damper admittance in XY, stiff in Z. Spiral or Lissajous search pattern with configurable amplitude/frequency
3. **Insertion detection:** Z-force signature + encoder position reaching expected depth

**Strengths:**
- Separates concerns cleanly
- The fine phase is highly tunable and inspectable
- Proven in industrial connectors (this approach is used in real production lines)

**Weaknesses:**
- Spiral search time hurts efficiency score
- Brittle to large pose estimation errors in coarse phase

---

### Strategy 4: Imitation Learning — ACT (Action Chunking with Transformers)

**The idea:** Collect demonstrations of successful insertions in Gazebo (via teleoperation or scripted policy), then train ACT to reproduce the visuomotor behavior end-to-end.

This is arguably **the highest-potential approach for the qualification phase** given the precision requirements and the availability of a capable simulator.

**ACT Overview (Zhao et al., 2023):**
- Learns from ~50–200 demonstrations
- Architecture: CVAE encoder + Transformer decoder
- Input: multi-view RGB images + joint states + (extended: F/T readings)
- Output: **chunk** of next k actions (joint positions or end-effector poses)
- Temporal ensembling smooths overlapping predictions
- Trains in a few hours on a single GPU (~80M parameters)
- Demonstrated: 88% on battery slot insertion, 96% on ziploc threading — precisely the precision scale needed here

**Extended to force feedback (Haptic-ACT, 2025):**
- Add F/T readings as an additional observation token via MLP projection
- Enables detecting failed insertions and triggering retries
- 80% vs 50% success rate gain on delicate manipulation vs vision-only ACT

**Pipeline:**
1. **Data collection** — Collect 100–500 demonstrations in Gazebo:
   - Use teleoperation (keyboard/SpaceMouse/game controller via `aic_model` template)
   - Or develop a scripted policy using ground-truth poses (available during dev) to generate trajectories
   - Record: 3-camera RGB + joint states + F/T + actions at 20Hz
   - Store as HDF5/MCAP files
2. **Training** — Train ACT on collected demonstrations:
   - Multi-camera input (all 3 Basler cameras as input tokens to transformer encoder)
   - Include F/T as additional observation modality
   - Action space: end-effector pose deltas or joint position targets
   - Chunk size k=50–100 (roughly 2.5–5 seconds of behavior at 20Hz)
3. **Deployment** — Load trained model weights in the `aic_model` ROS node, run inference at 20Hz

**Data needed:**
- 100–500 teleoperation or scripted demonstrations per connector type
- All stored in sim (no real robot needed for qualification)

**Models/Frameworks:**
- [LeRobot](https://github.com/huggingface/lerobot) — ACT + Diffusion Policy implementations, ROS2 compatible
- Original [ACT repo](https://github.com/tonyzhaozh/act)
- HuggingFace `lerobot` dataset format for storing demonstrations

**Strengths:**
- Proven on exactly this type of task (threading, slot insertion, battery insertion)
- Handles multimodality (different approach paths) via CVAE latent
- Relatively few demonstrations required (~100 per connector type)
- The 3-camera setup is essentially the ALOHA setup with wrist cameras — well-studied

**Weaknesses:**
- Sim-to-real gap is the main risk for Phase 2 (policies trained in Gazebo may not transfer to real UR5e directly)
- Training data must cover connector type variation for generalization
- Compounding errors during long insertion attempts (mitigated by chunking)

**Key papers:**
- Zhao et al. (2023): *Learning Fine-Grained Bimanual Manipulation with Low-Cost Hardware* (ACT original)
- Eljuri et al. (2025): *Haptic-ACT* — force/torque-augmented ACT for delicate manipulation
- ArXiv 2403.11898: *Visuo-Tactile Pretraining for Cable Plugging* — directly relevant: ACT + Diffusion Policy for cable plug insertion with F/T feedback

---

### Strategy 5: Imitation Learning — Diffusion Policy

**The idea:** Use a score-based diffusion model to learn the action distribution conditioned on observations. Diffusion Policy has shown strong performance on contact-rich tasks by explicitly modeling multi-modal action distributions.

**Diffusion Policy Overview (Chi et al., 2023):**
- Models the denoising process over action trajectories
- Naturally handles multi-modal distributions (different valid approaches to insertion)
- Can ingest high-dimensional visual observations
- CNN-based and Transformer-based variants

**For this challenge:**
1. Train on same demonstration data as ACT
2. Input: 3-camera RGB frames (concatenated or feature-extracted) + joint states + F/T
3. Output: trajectory of end-effector poses over a prediction horizon
4. Use DDPM or DDIM for denoising (DDIM is 10× faster at inference)

**Multimodal Diffusion for Force Feedback (FMT, 2025):**
- *Frequency-Aware Multimodal Transformer* fuses RGB + F/T via cross-attention in a transformer diffusion policy
- Achieves 83% success rate on gear assembly, battery insertion, box flipping — exactly the task class here
- F/T at high frequency + RGB at 20fps fused via frequency-aware embeddings

**Data needed:** Same as ACT (100–500 demonstrations in sim)

**Frameworks:** `lerobot` (HuggingFace) includes Diffusion Policy; `diffusion_policy` original repo (Chi et al.)

**Strengths:**
- Better handles multi-modal data than standard BC
- No mode collapse in CVAE (unlike ACT which can average between modes)
- Strong generalization

**Weaknesses:**
- Slower inference than ACT (iterative denoising, though DDIM mitigates this)
- More hyperparameters to tune
- Heavier compute for training

---

### Strategy 6: Reinforcement Learning with Domain Randomization (Sim-to-Real)

**The idea:** Train a policy from scratch in simulation using RL with a shaped reward, with heavy domain randomization to bridge the sim-to-real gap.

**Reward design:**
- `+1.0` for successful insertion (task success)
- `-distance_to_port` as dense shaping reward (encourages approach)
- `-force_penalty` if F/T exceeds safe threshold (safety)
- `-time_step` (efficiency)
- Optional: `+alignment_bonus` proportional to rotational alignment with port

**Domain randomization:**
- Port position ± 2mm around nominal
- Lighting conditions (ambient, directional intensity)
- Camera noise (Gaussian pixel noise, motion blur)
- Cable stiffness/mass properties
- Friction coefficients
- Initial gripper + connector orientation perturbations

**Algorithm choices:**
- **SAC** (Soft Actor-Critic) — best for continuous control, sample efficient
- **PPO** — stable, widely used, parallelizable
- **TD-MPC2** — model-based, more sample efficient
- **DreamerV3** — world model RL, learns from image observations

**For the insertion phase specifically:**
- RL excels at learning force-reactive insertion strategies
- Variable impedance control as the action space (train RL to tune impedance gains) rather than raw joint positions — this is the approach of *Luo et al. (2019)*, ICRA best paper: *RL on Variable Impedance Controller for High-Precision Assembly*

**Framework:** Isaac Sim (GPU-parallel RL training), MuJoCo (via `gymnasium-robotics`), `stable-baselines3`, `rsl_rl`, `skrl`

**Key papers:**
- Luo et al. (2019): *RL on Variable Impedance Controller for High-Precision Robotic Assembly*
- *Bridging the Sim-to-Real Gap with Dynamic Compliance Tuning for Industrial Insertion* (Autodesk Research, 2024): Force Planner + Gain Tuner framework, **84% real-world success on tight insertions** using sim-only RL training

**Strengths:**
- Can discover non-intuitive insertion strategies
- Domain randomization provides natural generalization
- Can be combined with force-feedback impedance control for safe exploration

**Weaknesses:**
- Sample inefficient — millions of simulation steps needed
- Reward shaping is difficult for sparse contact events
- Sim-to-real transfer remains challenging for cable physics

---

### Strategy 7: Hierarchical Policy — VLM Planner + Specialized Sub-Policies

**The idea:** Use a Vision-Language Model (VLM) or Vision-Language-Action model as a high-level task planner that decomposes the insertion task into sub-goals, and runs specialized sub-policies for each phase.

**Architecture:**
```
Camera images → VLM/VLA (e.g. OpenVLA, π0) → High-level goal (which port, approach direction)
                                              ↓
                         Sub-policy dispatcher (approach / align / insert / verify)
                                              ↓
                         Specialized sub-policies (one per phase, ACT or Diffusion Policy)
```

**Sub-policies:**
1. **Approach policy** — Move from reset pose to pre-insertion pose (large range, vision-based)
2. **Fine alignment policy** — Small XY corrections using close-up camera view + F/T
3. **Insertion policy** — Force-controlled linear motion with compliance
4. **Verification policy** — Detect successful insertion from force signature or visual confirmation

**VLA options:**
- `OpenVLA` — open-source, fine-tunable on in-domain data
- `π0` (Physical Intelligence) — state-of-the-art, though less accessible
- `Octo` — open-source generalist model

**Strengths:**
- Strong generalization across connector types via language/image grounding
- Specialization per phase can improve precision at each step
- The judges reward innovation — this approach would score bonus points

**Weaknesses:**
- High engineering complexity
- VLA inference can be slow (conflicts with cycle time)
- Requires more diverse training data

---

### Strategy 8: Keypoint Regression + Force-Reactive Motion Primitive Library

**The idea:** Detect semantic keypoints (connector tip, port center, port edges) from multi-view RGB, then use a library of motion primitives that are selected and parameterized based on detected keypoints and real-time F/T.

**Pipeline:**
1. **Keypoint detection** — Train a lightweight CNN/ViT to detect:
   - Connector tip 3D position (triangulated from 3 cameras)
   - Port center and orientation in 3D
2. **Motion primitive library** — Pre-defined and parameterized movement types:
   - `approach(target_pose, standoff=5cm)`
   - `linear_insert(direction, force_limit, depth)`
   - `spiral_search(radius, pitch, force_limit)`
   - `compliance_settle(stiffness, target_force)`
3. **Keypoint-conditioned primitive selection** — Based on estimated alignment error, select appropriate primitive and compute parameters

**Data needed:**
- Keypoint annotation on synthetic rendered images (easy to auto-label from ground-truth in sim)
- ~1000–5000 rendered images per connector type with keypoint labels

**Models:**
- `MediaPipe`-style keypoint detector or `ViTPose` adapted for connectors
- `DREAM` (Deep Robot-to-Camera Extrinsic Adaptation for Manipulation)

**Strengths:**
- Interpretable intermediate representation
- Easier to debug than end-to-end black-box policies
- Motion primitives provide natural safety constraints (force limits baked in)
- Faster cycle time than search-based methods

**Weaknesses:**
- Keypoint annotation effort
- Sensitive to keypoint detection failures (especially under occlusion)

---

### Strategy 9: Reinforcement Learning on the Insertion Phase Only (Hybrid)

**The idea:** Use a classical/learned coarse-approach policy to get near the port (leverage ground-truth poses during development for this phase), then train an RL policy specifically for the fine insertion phase — the hardest part.

This is a practical divide-and-conquer strategy well-suited for the qualification timeline.

**Architecture:**
- **Coarse phase:** Simple IK + MoveIt2 trajectory to pre-insertion waypoint using pose estimate
- **Fine phase:** RL policy trained on the last few centimeters of insertion

**Fine-phase RL state:**
- Relative end-effector pose to estimated port center (6D)
- F/T reading (6D wrench)
- Joint velocities
- Camera feature embedding (lightweight ResNet18)

**Fine-phase RL action:**
- Cartesian velocity + compliance gain adjustments
- Or: relative pose delta

**Why this works well:**
- The coarse phase is solvable classically
- RL for the fine phase converges much faster (smaller state/action space, dense reward easily shaped from F/T)
- Separation of concerns means less total training compute

**Literature:** *Watch Less, Feel More* (2024) — F/T guided RL policies for articulated object manipulation with better sim-to-real transfer by using F/T as primary feedback.

---

### Strategy 10: Diffusion Policy + Force-Impedance Hybrid Controller (Best Candidate for Winning)

**The idea:** Combine the generalization of Diffusion Policy with the safety and precision of impedance control. The policy outputs *desired end-effector poses* which are then tracked by an impedance controller with dynamically tuned stiffness. The F/T sensor closes the loop at the controller level rather than only at the policy level.

**Architecture:**
```
Camera images (3×) ──────────────────────────────────────────────────┐
Joint states + F/T + history ────────────────────────────────────────│
                                                                      ↓
                                                   Diffusion Policy (predict pose trajectory)
                                                                      ↓
                                                   Predicted desired pose Δ
                                                                      ↓
                                                   Variable Impedance Controller
                                                   (stiffness tuned from predicted force context)
                                                                      ↓
                                                   UR5e joint torques
```

**Key insight:** The diffusion policy operates at 20Hz and outputs pose references. The impedance controller operates at 500Hz+ and absorbs contact dynamics. This decoupling:
1. Makes the policy robust to dynamic model errors
2. Provides hardware-level force safety even if the policy makes wrong predictions
3. Closes the sim-to-real gap for contact forces (impedance control matches real robot behavior better than position control in contact)

**Training data:** 200–500 demonstrations in Gazebo, augmented by domain randomization (port pose, lighting, camera noise)

**Force-aware training:** Include F/T readings in the observation history (last 10 steps of F/T = 0.5 seconds of contact context). This lets the policy recognize failed insertions from force signatures and self-correct.

**Frameworks:** `lerobot` Diffusion Policy + custom ROS2 impedance controller. The `aic_controller` package already handles low-level control — this strategy layers on top of it.

**Key papers:**
- Chi et al. (2023): *Diffusion Policy*
- Luo et al. (2019): *RL on Variable Impedance Controller*
- *Bridging the Sim-to-Real Gap with Dynamic Compliance Tuning* (Autodesk, 2024)
- FMT (2025): *Multimodal Transformer Diffusion Policy with F/T and RGB cross-attention*

---

## 10. Data Strategy Summary

| Strategy | Data Type | Volume | Collection Method |
|---|---|---|---|
| Pose Est. + Admittance (1) | CAD models only | Toolkit assets | Provided |
| Visual Servoing (2) | None / minimal | — | — |
| ACT (4) | Sim demonstrations | 100–500 per connector type | Teleoperation or scripted policy in Gazebo |
| Diffusion Policy (5) | Sim demonstrations | 100–500 per connector type | Teleoperation or scripted policy in Gazebo |
| RL (6) | None (learns from reward) | Millions of env steps | Isaac Sim / Gazebo parallel rollouts |
| Hierarchical VLA (7) | Diverse image-action pairs | 1000+ episodes | Auto-generated + teleoperation |
| Keypoint (8) | Annotated RGB | 1k–5k images | Auto-labeled from sim ground truth |
| Hybrid RL/Classical (9) | RL fine-phase only | 100k–1M steps | Focused RL training |
| Diffusion + Impedance (10) | Sim demos + F/T | 200–500 episodes | Teleoperation in Gazebo with F/T logging |

---

## 11. Recommended Approach for the Team

Given the timeline (qualification deadline ~June 30) and the scoring structure, the following **phased approach** is recommended:

### Phase 0 — Baseline (Week 1–2)
- Get the classical admittance-controlled insertion working using **ground-truth poses** (available during dev)
- This gives a known-working baseline for scoring and F/T threshold calibration
- Use this to generate **scripted demonstrations** for IL training (infinite perfect data)

### Phase 1 — Imitation Learning (Week 2–5)
- Collect 200–500 scripted + ~50 teleoperated demonstrations per connector type in Gazebo
- Train ACT (fast, ~4hr on single GPU) using `lerobot`
- Augment with F/T observations (Haptic-ACT approach)
- Iterate on chunk size, camera input combinations

### Phase 2 — Add Diffusion Policy & Force Integration (Week 5–8)
- Train Diffusion Policy in parallel with ACT
- Layer impedance control wrapper on top of pose outputs
- Tune force safety thresholds against simulation penalty signals

### Phase 3 — Generalization (Week 8–10)
- Domain randomize port positions, lighting, cable properties
- Test on held-out connector types to verify generalization (key for advancing past qualification)
- Apply mixture of in-domain + domain-randomized data

### Phase 1 (Competition) — IVM Integration
- Once Intrinsic Vision Model becomes available, integrate it as the pose estimation backbone
- IVM promises sub-mm accuracy from standard RGB cameras with zero retraining — directly addresses the precision score

---

## 12. Critical Implementation Notes

**Respecting the force safety constraint:** The Axia80's 6D wrench should be monitored at every timestep. Build a safety wrapper in your policy that halts motion if any force component exceeds a tunable threshold (e.g., 20N) — regardless of what the learned policy predicts. This prevents disqualification.

**The 3-camera setup:** Treat the 3 wrist cameras as a mini stereo array. Camera calibration (intrinsics + extrinsics between all 3) is critical. In Gazebo, extract this from the SDF. For Phase 2 real robot, rigorous camera calibration using a ChArUco board is essential.

**Sim-to-real for Phase 2:** The #1 risk factor. Strategies to mitigate:
- Use position-based actions rather than velocity/torque commands (less sensitive to mass/inertia model errors)
- Layer impedance control at the controller level (absorbs contact model errors)
- Include F/T in observations (F/T is calibrated hardware — less sim-to-real gap than vision)
- Request real-robot MCAP bags from Intrinsic for fine-tuning (if available via discourse community)

**LeRobot compatibility:** Given existing experience with LeRobot on the AnalogON project, the HuggingFace `lerobot` framework is the natural choice — it provides ACT and Diffusion Policy out of the box, handles HDF5 dataset recording, and has clean ROS2 integration paths.

---

## 13. Summary Table

| Strategy | Task Success | Precision | Safety | Efficiency | Sim-to-Real | Data Effort | Complexity |
|---|---|---|---|---|---|---|---|
| 1. Pose + Admittance | ★★★ | ★★★ | ★★★★★ | ★★ | ★★★★ | ★ | ★★ |
| 2. Visual Servoing | ★★★ | ★★★ | ★★★★ | ★★★ | ★★★★ | ★ | ★★ |
| 3. Coarse/Fine Classical | ★★★ | ★★★ | ★★★★★ | ★★ | ★★★★ | ★ | ★★★ |
| 4. ACT | ★★★★ | ★★★★ | ★★★ | ★★★★ | ★★★ | ★★★ | ★★★ |
| 5. Diffusion Policy | ★★★★ | ★★★★ | ★★★ | ★★★★ | ★★★ | ★★★ | ★★★ |
| 6. RL + Domain Rand | ★★★★ | ★★★ | ★★★ | ★★★★ | ★★★ | ★★ | ★★★★ |
| 7. Hierarchical VLA | ★★★★★ | ★★★★ | ★★★ | ★★★ | ★★★ | ★★★★★ | ★★★★★ |
| 8. Keypoint + Primitives | ★★★★ | ★★★★ | ★★★★ | ★★★★ | ★★★★ | ★★★ | ★★★ |
| 9. Hybrid RL/Classical | ★★★★ | ★★★★ | ★★★★ | ★★★★ | ★★★★ | ★★ | ★★★ |
| **10. Diffusion + Impedance** | **★★★★★** | **★★★★★** | **★★★★★** | **★★★★** | **★★★★** | **★★★** | **★★★★** |

*★ = poor, ★★★★★ = excellent*

---

## 14. Key Literature

| Paper | Relevance |
|---|---|
| Zhao et al. (2023) — ACT | Core IL algorithm for precision manipulation |
| Chi et al. (2023) — Diffusion Policy | Strong BC baseline for contact-rich tasks |
| Eljuri et al. (2025) — Haptic-ACT | F/T-augmented ACT, 80% success on delicate manipulation |
| ArXiv 2403.11898 — *Visuo-Tactile Pretraining for Cable Plugging* | **Directly relevant** — ACT + Diffusion Policy for cable plug insertion |
| Luo et al. (2019) — RL + Variable Impedance | RL-tuned impedance for precision assembly |
| Autodesk Research (2024) — *Dynamic Compliance Tuning* | 84% real-world success sim-to-real RL for tight insertion |
| FMT (2025) — Multimodal F/T + RGB Diffusion | 83% success on gear/battery insertion via multimodal diffusion policy |
| Hogan (1985) — Impedance Control | Foundation theory for compliant manipulation |
| Kim et al. (2024) — OpenVLA | Open-source VLA for potential Phase 1 integration |

---

*Document compiled from: intrinsic-dev/aic GitHub repository, official challenge event page, Open Robotics Discourse, and robotics manipulation literature.*