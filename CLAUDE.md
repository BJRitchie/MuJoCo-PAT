# CLAUDE.md — Agent context for MuJoCo-PAT

Read this before making any changes. This file holds the **rules**: what must stay
true, and the recipes for extending the code. The reasoning and measurements
behind them live elsewhere:

| File | Holds |
|---|---|
| `README.md` | what exists, build, run |
| `docs/TUTORIAL.md` | a guided first session (run, drive, switch law, score offline, test) |
| `docs/DESIGN_NOTES.md` | derivations, measurements, known limitations, "Settled by measurement" |
| `docs/REALTIME.md` | loop timing, realtime scheduling, Jetson deployment |
| `docs/HANDOVER.md` | state at the end of the thesis, open problems, roadmap |
| `tools/thesis_eval/README.md` | the controller comparison and its findings |

Code comments and YAML written before December 2026 cite sections of "the
README" ("Constraint configuration", "Settled by measurement", "What the gain
costs", "Realtime scheduling, measured", the warm-start table, the realtime
section). Those sections are now in `docs/DESIGN_NOTES.md` (control, observer,
estimator, settled decisions) and `docs/REALTIME.md` (timing). The comments in
config files and library headers were left as they are on purpose: editing them
changes the hashes that `run_study.py`'s cache is keyed on.

## What this repo is

MuJoCo-PAT is a ROS 2 workspace (C++17 core, Python launch only) simulating a
planar air-bearing table for ISAM proximity operations research.
Physics: MuJoCo 3. Base control: PID (LQR/MPC future). Base navigation: direct,
EKF, IMU EKF. Arm control: NMPC (SQP / LMPC), OMPC, SMC.

## Glossary

| Term | Means |
|---|---|
| SQP-NMPC, `sqp` | `nmpc_node` with `full_nonlinear: true`: multiple-shooting SQP |
| LMPC, `iter` | `nmpc_node` with `full_nonlinear: false`: iterative linearisation |
| bench / offline | `contact_bench`: one process, no ROS, simulated time waits for the controller, deterministic |
| live | the deployed ROS 2 nodes against `pat_simulation` in real time (`tools/thesis_eval/live/`) |
| twin | the bench run of a live cell's exact scenario, sensors and seed |
| shipped / tuned | the committed YAMLs / those plus `tools/thesis_eval/tuned.json`'s overrides (what the thesis reports) |
| Tier 1 / 2 / 3 | failure handling: replay the last accepted plan (NMPC only) / safe mode, joint damping `τ = −kd·q̇`, auto-recovers / safe mode latched |

## Package scope

| Package | Status | Notes |
|---|---|---|
| `pat_msgs` | ✅ | ThrusterCommand, ControlError |
| `pat_rt` | ✅ | Header-only, zero-ROS realtime primitives: `SeqlockMailbox` / `SpscRing` (`rt_mailbox.h`) and `applyAffinity` / `applyRealtimePolicy` / `lockMemory` / `PeriodicWaker` (`rt_thread.h`). Every periodic-loop thread (arm control, arm observer, base navigator) uses these rather than its own copy; `PeriodicWaker`'s resync must stay before the sleep, or the loop runs at half rate (`PeriodicWaker.CheckingAfterTheWorkWouldHalveTheRate`). |
| `pat_sensors` | ✅ | Static lib, zero-ROS, zero-MuJoCo, no dependencies: `SensorModel` / `SensorChannel` (`sensor_model.hpp`), the seeded per-channel noise, bias walk, delay and rate model. Shared by `pat_simulation` (which corrupts what it publishes with it; `pat_simulation/sensors/sensor_model.hpp` forwards to it) and `pat_arm_control`'s benches (which corrupt what the controller is told). |
| `pat_platform_description` | ✅ | shared xacro macros: `pat_platform_bus` (real PAT bus) + `piper_planar_arm` (planar 3R). Consumed by `pat_simulation` and `pat_arm_control`; expanded to MJCF at build time. |
| `pat_simulation` | ✅ | MuJoCo simulation node (the hardware stand-in). `/chaser/imu` publishes from the physics loop at `imu_rate_hz` (default = `pub_rate_hz`); every sensor channel is built with the period it is actually advanced at, since `delay_s` / `rate_hz` / `bias_walk_std` are counted in calls. `config/sensors_flight.yaml` is a flight-sensing overlay (`sensor_profile:=`); `nav_bench` scores `pat_gnc`'s estimator against MuJoCo truth offline and deterministically (`--seeds N` for NEES consistency, `--no-position`, `--latency-scale`). |
| `pat_gnc` | ✅ | IController + INavigator; PID, DirectNav, EKF, and `ImuEkf` (`navigation/imu_ekf.hpp`): the IMU-driven error-state EKF for flight sensing — gyro/accel bias states, late measurements placed by exact state-history replay, χ² gating, allocation-free. Two executables share one navigator factory (`src/navigator_factory.hpp`): `gnc_node` (navigator + PID station-keeping, thrusts) and `nav_node` (navigator only; `navigator: raw` is `RawFlightNavigator`, the flight sensors with no estimator, kept identical to `contact_bench --state-source raw`; on its own `SCHED_FIFO` thread via `pat_rt`, publishes `/chaser/nav/odom`, safe alongside `pat_arm_control`). `nav_node` times a worst-case replay at startup and refuses a `imu_ekf.history_len` / `nav_hz` it cannot meet. **PID gains / `planar_dynamics.hpp` still tuned for a 15 kg chaser — the bus is now 49 kg; retune pending.** |
| `pat_robotics` | ✅ | IJointController + JointPID + ArmController, arm_control_node. IManipulator (FK/IK/Jacobian) still a stub |
| `pat_arm_control` | ✅ | Dual-arm task-space control (port of VORTEX `fswAlgorithms/jointControl`), one node type per law: `nmpc_node` (acados/HPIPM QP; SQP or LMPC), `ompc_node` (`ArmOMPC`) and `smc_node` (`ArmSMC`); plus `ee_target_publisher` (stand-in mission node: waypoints, circle, rectangle, teleop), `ee_teleop_node`, a momentum disturbance observer, a joint Kalman filter, and the benches. **Invariants below.** |
| `pat_vision` | ❌ Phase 3 | Not created |
| `pat_telemetry` | ✅ | Merges `joint_states`/`torque_command` by name and publishes each arm's EE distance from setpoint (`/chaser/telemetry/*`) for live plotting (PlotJuggler, dev image only — see `docker/Dockerfile`'s `dev` stage). Builds for `runtime` too; touches only existing sim/hardware-boundary topics, so it works unchanged against real hardware. |

### `pat_arm_control` invariants

Each line is something that broke, or was measured, before. The reasoning is in
`docs/DESIGN_NOTES.md` under the section named.

**Control laws**
- SMC is **re-derived, not copied**: VORTEX's signs cannot give a stable surface
  (derivation in `arm_smc.h`; "Control laws: the OMPC and SMC ports"). OMPC/SMC are
  closed-form `OneStepController`s: no solver, no state between ticks, 1 allocation
  per tick, the torque limit a clamp, not a constraint.
- NMPC weights `Q_pos`/`Q_vel`/`R` are `[x, y, θz]` and **all three components apply**.
- A failed or non-finite solve enters the sticky safe mode (`safe_mode.*`), never an
  approximate command.

**Constraints** ("Settled by measurement")
- The default is a **soft joint box with hard torque rows**
  (`qp.soft_joint_limits: true`, `soft_torque_limits: false`). The box's slack is
  the only thing that recovers a joint parked outside its limit. Soft torque rows
  collapse on aarch64 (21.7% availability against 96.7%). Do not change either
  without rerunning `DISABLED_ConstraintStudy.Ladder` **on both architectures**.
- `relax_box_to_contain_x0` applies to a hard box only. Never make the box hard
  without it, and leave it off with a soft box, where it weakens the restoring slack.
- The rollout's position clamp goes to the **MJCF range, not the configured
  margin**: clamping to the margin makes the joint box vacuous.

**Realtime**
- The control path is allocation-free apart from `computeControl`'s returned vector.
  `RealtimeProfile.ControlTickAllocationCountIsBounded` and
  `SteadyStateTicksDoNotKeepAllocating` guard it; `DISABLED_AllocStudy.Attribution`
  locates a regression.
- Never convert message stamps with `rclcpp::Time`/`Duration` in the arm node. They
  throw on negative values and kill the controller; use `toSeconds`.

**Reference**
- A trajectory window is scored per horizon node at `t_now + k·Ts`, with `t_now`
  the joint_states **stamp**, never the ROS clock on the control thread.
- With no window, every node gets the static setpoint, bit-identical to the
  setpoint path (`Reference.AConstantWindowIsExactlyTheStaticSetpoint`). Keep it so.
- Teleop windows predict the **latest** command held, never a queue of past ones.
  `ee_teleop_node` is built only where X11 exists and is in no launch file.
- The preview's gain and its failure past ~3–4× speed are in "Trajectory preview".
  `contact_bench --trajectory circle|rectangle --ab-preview|--sweep-speed`
  measures them.

**Observer** ("Disturbance observer")
- `observer: "momentum"` runs it on its own RT thread (`rt_cpus_observer`). It
  publishes `/chaser/arm/<side>/disturbance` and defaults to `"none"`.
- **`observer.ff_gain` ships at 0 and must stay there until velocity sensing is
  characterised.** At σ = 0.01 rad/s the estimate noise (~0.52 N·m) dwarfs the
  feedforward cap (0.075 N·m). The offline recovery figures were taken on exact
  state and are upper bounds.
- `observer.gain: 20` is settled ("What the gain costs").
- Score the observer offline in `contact_bench`, not on the live stack, whose
  run-to-run variance swamps the comparison.

**Tuning**
- The committed YAMLs are the "shipped" values. The thesis reports them with
  `tools/thesis_eval/tuned.json` applied (`docs/HANDOVER.md`).
- Changing any config file or the bench binary invalidates `run_study.py`'s
  cache, so every study reruns.

## Sim-to-real: the constraint that governs everything

`pat_simulation` is a software stand-in for physical hardware. It publishes
sensor data and subscribes to actuator commands on the same ROS 2 topics that
real hardware drivers would use. `pat_gnc` has no knowledge of whether the
data comes from MuJoCo or real sensors.

At deployment, `pat_simulation` is removed and replaced by physical driver
nodes that expose the same topic interface. The algorithm packages (`pat_gnc`,
`pat_robotics`, `pat_arm_control`, `pat_vision`) are deployed unchanged — the
`runtime` container image is literally `colcon build --packages-skip pat_simulation`.

**Consequence for development:** Never add simulation-specific topics,
parameters, or logic to algorithm packages. Never add ROS headers to algorithm
library headers (`include/pat_gnc/...`). If you find yourself adding a
conditional "if in simulation" to an algorithm node, that is a design error.

## Environment setup

**Preferred: the container.** Multi-stage `docker/Dockerfile`:

```
base → acados (v0.4.2, HPIPM only) / mujoco (arch tarball) → ws-base
     → dev     (x86; toolchain + desktop + GLFW; NO baked workspace build)
     → runtime (headless; bakes colcon build --packages-skip pat_simulation — Jetson image)
```

`docker-compose.yml` is the single source of truth (VORTEX-style): `service:
dev`, `user: "${UID}:${GID}"` (from `.env`), `./:/ws` bind (colcon builds into
`./build` + `./install` on the host, like VORTEX builds into `/workspace` — no
named volumes), `network_mode/ipc/pid: host` (ROS 2 DDS SHM discovery needs all
three), X11 socket. The `dev` image has a `dev` user at UID/GID 1000 and
auto-sources ROS + overlay for every shell.

```bash
xhost +local:docker
# one-time if you've built on the host: rm -rf build install log
docker compose up -d dev             # builds the image on first run, starts it in the background
docker compose exec dev bash         # attach a shell — use this for EVERY terminal, first included
colcon build                         # ~10-15 min first time, serial
```

Use `up -d` + `exec`, not `docker compose run --rm dev bash` — `run --rm` tears the
container down the moment that one shell exits, killing anything else running
inside it (a background `ros2 launch`, a second `exec`'d shell) and forcing a
full re-attach next time. `up -d` starts the one persistent, named container
(`mujoco_pat_dev`) that every subsequent `docker compose exec dev bash` (or
`docker exec mujoco_pat_dev bash`) reliably attaches to — open as many shells
into it as you want. `docker compose down` stops it when you're done (or just
leave it running; `docker compose up -d dev` on an already-running container is
a no-op).

`.devcontainer/devcontainer.json` just references the compose `dev` service
(+ VS Code extensions + a first-build `postCreateCommand`). CI
(`.github/workflows/ci.yml`) builds `dev`/`runtime` via `docker buildx`.
`BUILD_JOBS` / `MAKEFLAGS=-j2` / `--parallel-workers 1` keep compiles
near-serial — the reference dev box is RAM-tight (see Common failures).

**Bare host:** `source setup.sh` — sets `MUJOCO_DIR` (default `~/.mujoco`,
descends into `mujoco-3.x.x/`) and `ACADOS_SOURCE_DIR` (default `~/acados`),
sources ROS 2 Humble + the install overlay. acados must be built from source
first (see the `acados` stage in `docker/Dockerfile` for the recipe).

```bash
MUJOCO_DIR=/your/path ACADOS_SOURCE_DIR=/your/acados source setup.sh
```

Do NOT add MUJOCO_DIR / ACADOS_SOURCE_DIR / CMAKE_PREFIX_PATH / LD_LIBRARY_PATH
to `~/.bashrc`.

## Build and test

```bash
source setup.sh                 # or work inside the container
colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
source install/setup.bash
colcon test --packages-select pat_sensors pat_gnc pat_robotics pat_simulation pat_arm_control
colcon test-result --verbose
```

## ROS 2 topic contracts

These topics are the boundary between the hardware interface and the algorithm
nodes. `pat_simulation` plays the role of the hardware interface in simulation;
physical driver nodes play it on real hardware. The algorithm nodes are
identical in both cases.

| Topic | Publisher in sim | Publisher on real hw | Subscriber |
|---|---|---|---|
| `/chaser/odom` | `pat_simulation` | motion capture driver | `pat_gnc`, `pat_arm_control` (default) |
| `/chaser/nav/odom` | `pat_gnc` `nav_node` (fused estimate, covariance filled) | same | `pat_arm_control` when `odom_topic:=/chaser/nav/odom` (`with_nav:=true` on `full_stack_nmpc.launch.py`) |
| `/chaser/imu` | `pat_simulation` | IMU driver | `pat_gnc` |
| `/target/odom` | `pat_simulation` | motion capture driver | `pat_gnc` |
| `/chaser/thruster_command` | `pat_gnc` | `pat_gnc` | `pat_simulation` / thruster driver |
| `/chaser/gnc/control_error` | `pat_gnc` | `pat_gnc` | logging / diagnostics |
| `/chaser/arm/joint_states` | `pat_simulation` | arm encoder driver | `pat_robotics`, `pat_arm_control` |
| `/chaser/arm/joint_setpoint` | mission/teleop node (not built) | mission/teleop node | `pat_robotics` (joint-space PID) |
| `/chaser/arm/<side>/ee_setpoint` | `ee_target_publisher` (`pat_arm_control`) or a mission/teleop node | mission/teleop node | `pat_arm_control` (task-space, `geometry_msgs/PoseStamped`, planar — x, y, yaw) |
| `/chaser/arm/<side>/ee_trajectory` | `ee_target_publisher` (`pattern: circle\|rectangle`) or a mission planner | mission planner | `pat_arm_control` (`trajectory_msgs/MultiDOFJointTrajectory`: sampled EE pose/vel/acc, `time_from_start` from `header.stamp`; followed with a per-node reference while the measurement stamp lies inside it, preferred over `ee_setpoint`) |
| `/chaser/arm/<side>/ee_teleop` | `ee_teleop_node` (`pat_arm_control`, X11 keyboard) | teleop device | `ee_target_publisher` (`pattern: teleop`; `geometry_msgs/TwistStamped`, world-frame EE velocity intent; published every poll, zero when idle; only the latest is used, stale after `teleop.cmd_timeout`) |
| `/chaser/arm/<side>/ee_teleop_reset` | `ee_teleop_node` | teleop device | `ee_target_publisher` (`std_msgs/Empty`: send that arm's target home) |
| `/chaser/arm/<side>/ee_pose` | `pat_arm_control` (measured EE pose, `geometry_msgs/PoseStamped`, world) | `pat_arm_control` | mission/teleop node, diagnostics |
| `/chaser/arm/torque_command` | `pat_robotics` **or** `pat_arm_control` | same | `pat_simulation` / arm motor driver |
| `/clock` | `pat_simulation` (MuJoCo's simulated time, published before every newly stamped message, so at the faster of `pub_rate_hz` and `imu_rate_hz`) | **none** — run with `use_sim_time:=false` | every node with `use_sim_time:=true` (the launch default) |

`pat_simulation` stamps every message it publishes with simulated time and
publishes `/clock` from the same value, so stamps and every node's ROS clock
agree with the physics. Stamps are what `pat_gnc`'s IMU filter integrates
between, so they must be real: on hardware the drivers stamp with acquisition
time and `use_sim_time` is false. Periodic loops never run on the ROS clock —
every timer here is a wall timer or a `pat_rt::PeriodicWaker`, and log
throttles use a steady clock — so the sim clock changes stamps, not cadence.

The three `JointState` arm topics are matched **by name** (not array position)
— `joint_states` populates `name`+`position`+`velocity`; `joint_setpoint`
populates `name`+`position`; `torque_command` populates `name`+`effort`.
`pat_robotics` and `pat_arm_control` are alternatives on `torque_command` (run one
or the other for a given set of joints); the name-matching lets two
`pat_arm_control` node instances (left/right arm) coexist on the one topic. This,
plus `pat_simulation`'s `arm_joint_names`/`arm_actuator_names` params and each
controller's `joint_names` param, is what lets joints — or a whole second arm —
be added via model + YAML config only: see "Adding an arm joint" below.

Do not rename a topic without updating both `pat_simulation` and the matching
hardware driver, and recording the change in this file.

## Extension patterns

### Adding a new base controller (e.g. LQR)

1. Create `include/pat_gnc/control/lqr_controller.hpp` — inherit `IController`
2. Create `src/lqr_controller.cpp`
3. Add `src/lqr_controller.cpp` to `pat_gnc_lib` in `CMakeLists.txt`
4. Add `else if (ctrl_type == "lqr")` in the `gnc_node.cpp` factory
5. Set `controller: "lqr"` in `config/pid.yaml`

No other files change.

### Adding a new navigator (e.g. UKF)

Same pattern: inherit `INavigator`, add `else if` in factory, update YAML.

### Adding a new scenario (e.g. docking)

1. Add `config/scenarios/docking.yaml` with initial conditions and goal
2. Pass as launch argument: `ros2 launch full_stack.launch.py scenario:=docking`
3. No node code changes required

### Adding an arm joint (or a whole second arm)

Everything arm-related is name-driven (MuJoCo joint/actuator names, matched
by name in `sensor_msgs/msg/JointState` messages) — no source changes:

1. Add the `<body>`/`<joint>`/`<motor>` in the xacro — for a new arm segment,
   `src/pat_platform_description/xacro/piper_planar_arm.xacro`; for a whole new
   limb, add a `pat_platform_bus`-style instantiation. Both `air_bearing_table`
   and `pat_platform_planar` regenerate.
2. Append the joint/actuator names to `pat_simulation`'s `arm_joint_names`/
   `arm_actuator_names` in `config/simulation.yaml`
3. Update the controller config:
   - PID: `pat_robotics/config/pid.yaml` `joint_names`/`pid.*`
   - `pat_arm_control`: the law's file (`config/nmpc.yaml`) — the per-node
     `joint_names` / `owned_joints` / `limits.*` (this arm's joints) — and
     `config/arm_common.yaml`'s `model_joint_names` / `model_tau_max` (ALL
     model joints, MuJoCo body-tree order, shared by every law)

Multiple controller instances can share `/chaser/arm/*` since messages are
name-matched and each instance only touches its own joints (that is how
`pat_arm_nmpc_left` / `_right` coexist). `IJointController`/`JointPID` follow
the same `IController`/`PIDController` extension pattern for any future
per-joint control law.

### Adding an arm control law to `pat_arm_control` (e.g. SMC)

Each law is its own executable and node type, so a launch file can run any
mix. The law is chosen by which executable is launched; there is no
`controller:` key, and switching law or retuning needs a restart, never a
rebuild.

The two closed-form laws, `ArmOMPC` and `ArmSMC`, are the worked examples:
read them first, then copy the shape. (A law that needs a solver or a horizon
inherits `TaskSpaceController` directly, as `ArmNMPC` does.)

1. **Law class**: `include/pat_arm_control/control/<law>/arm_<law>.h` +
   `src/control/<law>/arm_<law>.cpp`.
   - A closed-form law inherits `OneStepController` and implements only
     `Eigen::Vector3d taskForce(const TaskState&)`: the planar task-space force
     for `e = p_d - p`, `edot`, `a_d`, `v_ee`, `Jdot*qdot` and `L^-1 =
     J H_g^-1 J^T`, such that the joints are commanded `J^T tau_task + Cv`. The
     base does the reduced model, safe mode, the torque mapping and clamp, the
     profile and the trace. Use fixed-size Eigen types in `taskForce` (and
     `noalias()` where a dynamic matrix multiplies into one) to keep the tick at
     one allocation; `DISABLED_SmcAllocStudy.Attribution` shows how to find a
     stray one.
   - A law with a solver inherits `TaskSpaceController` and implements
     `controlLawImpl(q, v)` plus the five `IArmController` profile/trace methods
     the base leaves open.
   Params: `struct <Law>Params : ControllerParams`. Derive the law on paper
   first and put the derivation in the header: the SMC's signs are the example
   of what a port can get wrong.
2. **Loader**: `control/<law>/<law>_config.{h,cpp}`,
   `load<Law>Params(ParamSource&, const ArmJoints&)`. It calls
   `loadControllerParams` first, for the shared keys (owned joints and limits,
   torque limits, safe mode, feedforward), then reads the law's own keys
   (`loadTriple` for an `[x, y, θz]` vector). That loader is the only place the
   law's key names exist. Add the `.cpp` files to `pat_arm_control_lib`, and a
   test file to `test_pat_arm_control` (parameters, a pose held at rest, a step
   response on the real model, an allocation bound).
3. **Node**: `src/nodes/<law>_node.cpp`, a copy of `ompc_node.cpp` with its
   factory and `ControlLaw{"<law>", make<Law>}`. In CMake, add an executable
   linked to `pat_arm_control_node`, and install it. The node is then
   `pat_arm_<law>`, and it logs as `pat_arm_<law>[side]`.
4. **Config**: `config/<law>.yaml` with the law's `/**` tuning and
   `pat_arm_<law>_left` / `_right` blocks (`arm_side`, `ee_site_name`,
   `joint_names`, `owned_joints`, `limits.*`, `rt_cpus*`). Shared settings stay
   in `arm_common.yaml` — do not copy them.
5. **Launch and tools**: `launch/arm_<law>.launch.py`, a copy of
   `arm_ompc.launch.py`; add the law to `full_stack_nmpc.launch.py`'s `law:=`
   include list and to `run_trial.sh`'s `-l` check and `ARM_NODES` guard; and to
   `bench_yaml`'s loader dispatch and `contact_bench`'s `ArmProbe` so it can be
   scored offline.

**Running laws side by side:** they all publish on `/chaser/arm/torque_command`,
name-matched, so different laws on DIFFERENT arms just work (NMPC left, SMC
right). Two laws on the SAME joints fight. For a shadow comparison, remap
the second one's `/chaser/arm/torque_command` (and `/chaser/arm/<side>/ee_pose`)
to a topic the sim does not read — a launch-file remap, no code.

`contact_bench --law nmpc|ompc|smc` scores any law offline on identical
deterministic scenarios (the default, `nmpc`, prints exactly what it always
did); `--no-preview`, `--ab-preview` and `--sweep-speed` are NMPC-only because
they compare a horizon's preview. `nmpc_bench` measures the QP and is
NMPC-only. `summarise_timing.py` completes a window on the next one opening, so
a law without a `qp_iter` line parses.

**Thesis comparison:** `tools/thesis_eval/` (README there) runs every law through
a matrix of `contact_bench` scenarios and draws the figures. The bench flags it
relies on are `--summary-csv`/`--series` (one metric row per run, and the
per-tick record: metrics in `src/bench/metrics.{h,cpp}` and `run_summary.cpp`,
unit-tested), `--set key=value` (any YAML key, applied before the loaders, so an
unknown key is still refused), `--step DX,DY[,T]`, `--partner hold|mirror|same`,
`--disturb-torque`, and `--state-source exact|noisy|ekf|raw` with `--noise`,
`--delay-ticks`, `--seed`, `--nav-warmup`, `--joint-filter kalman`
(`src/bench/state_source.h`: seeded `pat_sensors` noise; the flight sensors raw
or through `pat_gnc`'s `ImuEkf`; optionally a `JointKalmanFilter` on the
encoders). `--base-damping 0` is a frictionless
table, which every thesis study runs on; a negative value keeps the MJCF's own
damping. Scoring always reads plant truth, never the state the controller was
told. With none of these flags the
bench's printed output is unchanged, byte for byte. A change to the bench binary
or to any config file invalidates `run_study.py`'s cache, so every study reruns.

## Package architecture pattern

Every C++ package follows this exactly — do not deviate:

1. `{pkg}_lib` — static library, **zero ROS dependency**. Eigen3 for `pat_gnc`
   / `pat_robotics`; `pat_arm_control_lib` additionally links MuJoCo (rigid-body
   dynamics) and acados/HPIPM (the QP) — numerical libs, still no ROS.
2. `{pkg}_node.cpp` — thin ROS 2 wrapper: subscribe → call lib → publish
3. `test/` — GTest tests that link only against `{pkg}_lib`

Algorithm logic in the lib. ROS I/O in the node. `pat_arm_control` exposes the
lib entrypoints `IArmController::computeControl(q,v)` and `currentEePose(q,v)`; the
node assembles the free-base MuJoCo `q`/`v` from `odom_topic` (default
`/chaser/odom`; `/chaser/nav/odom` for the fused estimate) + all joints of
`/chaser/arm/joint_states` and publishes only its own joints' effort.

`pat_arm_control` is laid out for more than one control law. `src/` mirrors
`include/pat_arm_control/`:

```
common/        param_source.h (ROS-free ParamSource), profiling.h (PhaseStat, Tally, ScopedTimer)
dynamics/      FloatingBaseDynamics: M, generalised Jacobian, base elimination,
               integrateStep. The plant, not a controller
control/       IArmController (what the node and benches call),
               TaskSpaceController (everything a law shares: reference, owned
               joints and torque limits, safe-mode Tiers 2/3 and the exception
               guard, disturbance feedforward), ControllerParams,
               controller_config (shared key loaders: joints, observer, anchor)
control/one_step_controller.h   OneStepController: the base for a closed-form law
               (reduced model, L^-1, safe mode, torque mapping, profile, trace)
control/nmpc/  ArmNMPC, NMPCParams + loadNmpcParams, the acados/HPIPM QP
control/ompc/  ArmOMPC (one-step MPC), OMPCParams + loadOmpcParams
control/smc/   ArmSMC (sliding mode), SMCParams + loadSmcParams
observers/     IDisturbanceObserver, MomentumObserver
estimation/    JointKalmanFilter: per-joint [q, qdot] Kalman filter for encoder
               readings, allocation-free; JointReadingFilter runs it in the node
               (`joint_filter: kalman`, default "none"), fusing each joint_states
               message once by its stamp -- the same filter as contact_bench's
               --joint-filter kalman (JointReadingFilter.OneReadingPerPeriodIsTheBenchFilter)
reference/     reference window, trajectory shapes, teleop (own dependency-free lib)
src/nodes/     ROS nodes, headers private: ArmControlNode (law-agnostic, split
               into node/loop/observer/report), nmpc_node.cpp, ompc_node.cpp,
               smc_node.cpp, ros_param_source.h,
               ee_target_publisher, ee_teleop
src/bench/     nmpc_bench, contact_bench, contact_scenario, bench_yaml
test/support/  alloc counter, NMPC fixtures; one test file per suite
```

The CMake libraries are:
- `pat_arm_control_reference`: `reference/`, with no dependencies;
- `pat_arm_control_lib`: everything else in `include/`, with no ROS;
- `pat_arm_control_node`: the shared node, linked into each law's executable;
- `pat_arm_control_bench`: the bench support code, shared with the tests.

Every key name lives in the library's loaders (`controller_config.cpp`,
`nmpc_config.cpp`), read through a `ParamSource`: `RosParamSource` in the node,
`bench::YamlParamSource` in the benches. The node and the benches therefore
cannot map a key differently.

Config is two files per law, loaded in order:
- `config/arm_common.yaml`: the settings every law shares, under `/**` (model
  joints and torque limits, safe-mode Tiers 2/3, base anchor, realtime
  scheduling, observer);
- the law's own file: `config/nmpc.yaml`, `ompc.yaml` or `smc.yaml`, holding
  that law's tuning under `/**` and its per-arm `pat_arm_<law>_left` / `_right`
  blocks.

The launch files take both files, as `common_params_file` and `params_file`.

The lock-free mailbox/ring and the realtime thread helpers live in `pat_rt`,
shared with any other node that runs a periodic loop on its own thread.

**Node and log names come from the law's tag:** `nmpc_node` runs
`ControlLaw{"nmpc", ...}`, so its node is `pat_arm_nmpc` (launched as
`pat_arm_nmpc_left` / `_right`) and it logs as `pat_arm_nmpc[side]`; `ompc_node`
and `smc_node` likewise. These
names key the per-node YAML blocks. `run_trial.sh` and `summarise_timing.py`
parse the executable name and log tag, and accept any `<tag>_node` /
`pat_arm_<tag>`. `pat_robotics`'s executable is still called
`arm_control_node`, so always qualify executables by package in launch files.

## MuJoCo XML conventions

- Models are **xacro**, expanded to a single self-contained MJCF at build time
  (`add_custom_command` → `xacro -o *.xml`, installed to the package share;
  the node `mj_loadXML`s the generated `.xml`):
  - `src/pat_simulation/models/environment/air_bearing_table.xacro` → the sim
    scene (chaser on `chaser_x/y/yaw` + thrusters + target + walls)
  - `src/pat_arm_control/models/pat_platform_planar.xacro` → the NMPC's *internal*
    dynamics model (same bus + arms on a `<freejoint>`, no scene furniture)
  - shared macros in `src/pat_platform_description/xacro/`: `pat_platform_bus`
    (real PAT bus: 0.6×0.5×0.305 m, 49.22 kg, real inertia) and
    `piper_planar_arm` (planar 3R; joints 1/4/6 welded, `mount_xyz` param).
    Edit the arm/bus geometry here — both consumers pick it up.
- The generated MJCF must still be one flat file: never use MuJoCo's own
  runtime `<include>`. `<xacro:include>` (build-time text expansion) is fine.
- `<actuator>` must be a direct child of `<mujoco>`, not inside `<worldbody>`
- Joint naming: `{vehicle}_{axis}` e.g. `chaser_x`, `target_yaw`. Arm joints are
  the Piper numbering `joint{2,3,5}_{L,R}` (1/4/6 are welded), each paired with
  a `motor{2,3,5}_{L,R}` `<motor>` actuator.
- Actuator index order: thrusters `[fwd=0, aft=1, port=2, stbd=3]` (must match
  `ThrusterCommand.force[4]`), then the 6 arm motors (4..9). `nu == 10`.
- Arm joints always use `<motor>` (raw torque), never `<position>`/`<general>`
  with an implicit PD gain — the controller owns the loop; a servo would fight it
- Gravity disabled: `gravity="0 0 0"` in `<option>` — do not re-enable
- Physics dt = 2 ms (500 Hz). GNC control = 10 Hz, arm NMPC = 100 Hz (`control_hz`,
  matched to publishing so it never re-solves on a state it already used).
  Publishing = 100 Hz.

## State conventions

State vector: `[px, py, theta, vx, vy, omega]`
- Metres, radians, m/s, rad/s
- Positive theta = CCW from above (right-hand rule)
- Angle wrapping: always `std::remainder(a, 2.0 * M_PI)` — never `fmod`
- Thruster forces enter `PlanarDynamics::f()` in the **body frame**; rotation
  to world frame happens inside `f()`

## Things not to do

- Do not modify `~/.bashrc` for MuJoCo / acados paths — use `setup.sh` or the container
- Do not add ROS headers to `pat_gnc/include/`, `pat_robotics/include/`, or
  `pat_arm_control/include/` (MuJoCo + acados/Eigen are allowed there — they are
  numerical libraries, not the simulator)
- Do not use MuJoCo's runtime `<include>` in the generated MJCF
- Do not use `fmod` for angle arithmetic — use `std::remainder`
- Do not add simulation-specific logic to `pat_gnc` / `pat_robotics` / `pat_arm_control`
- Do not hardcode machine paths — use `FindPackageShare` in launch files
- Do not run GNC station-keeping alongside `pat_arm_control` (it models a
  free-floating base; thrusting to hold the chaser double-counts arm reaction)
- Do not bump the acados pin off `v0.4.2` without checking `d_ocp_qp_dim_set_nsbx/_nsg`
  still exist — `v0.5.x`'s HPIPM dropped them
- Do not create `pat_vision` unless asked — it is Phase 3 (`docs/HANDOVER.md`)

## Common failures

| Symptom | Cause | Fix |
|---|---|---|
| `find_package(mujoco)` / `find_package(acados)` fails | `CMAKE_PREFIX_PATH` / `ACADOS_SOURCE_DIR` not set | `source setup.sh`, or build in the container |
| `acados_c/ocp_qp_interface.h: No such file` | acados not installed on the host | build acados (see `docker/Dockerfile` `acados` stage) or use the container |
| `d_ocp_qp_dim_set_nsbx was not declared` | acados newer than `v0.4.2` | pin `ACADOS_REF=v0.4.2` |
| `mj_loadXML` error at runtime | Wrong `model_path` / stale generated MJCF | Rebuild; check the launch file |
| Topic `/chaser/odom` silent | Overlay not sourced or node crashed | `source install/setup.bash`; check `ros2 node list` |
| Tests not found | `BUILD_TESTING` not ON | Pass `-DBUILD_TESTING=ON` |
| Angle divergence past ±π | Missing `wrapAngle` | `std::remainder(a, 2*M_PI)` after every angle update |
| VS Code dies during `colcon`/`docker build` | `systemd-oomd` killing the session cgroup under memory pressure | build in a separate terminal; `--build-arg BUILD_JOBS=1`; raise `ManagedOOMMemoryPressureLimit`, add swap (dev box is 15 GiB) |
| `docker build` OOM / host thrash | `-j$(nproc)` compiles | Dockerfile already forces `BUILD_JOBS=1` / `--parallel-workers 1`; raise only with RAM headroom |
