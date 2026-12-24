# MuJoCo-PAT

A simulator and control stack for the Planar Air-bearing Table (PAT): a 49 kg
chaser bus with two planar arms floating on a 2 m × 2 m table, for in-space
assembly and manufacturing (ISAM) proximity-operations research.
**Stack:** C++17 · ROS 2 Humble · MuJoCo 3 · Eigen3 · acados/HPIPM · Docker

![The simulated scene: the chaser bus with its two arms, and the target](docs/assets/thesis/scene.png)

The simulator publishes and subscribes on exactly the topics real hardware
drivers would use. The control and estimation packages run unchanged against
either: the `runtime` image is the same build with the simulator left out.

**The thesis result**, in short: of four task-space arm controllers (SQP-NMPC,
iterative-linearisation NMPC, one-step MPC and sliding mode), SQP-NMPC tracks most
accurately on every trajectory up to 3× speed, and is the only one that enforces
joint limits. The result holds on the live stack with flight sensing, and fits
the 10 ms control period on a Jetson Orin Nano with a cold-start QP setting.
Details are in [`docs/HANDOVER.md`](docs/HANDOVER.md) and
[`tools/thesis_eval/`](tools/thesis_eval/README.md).

## Documentation

| Read | For |
|---|---|
| this README | what exists, how to build it, how to start it |
| [`docs/TUTORIAL.md`](docs/TUTORIAL.md) | **start here**: a guided first session, from a fresh clone to a scored controller |
| [`CLAUDE.md`](CLAUDE.md) | the rules for changing the code: architecture, topic contracts, conventions, recipes for adding a controller, law, navigator or joint. Written for contributors and coding agents alike |
| [`docs/DESIGN_NOTES.md`](docs/DESIGN_NOTES.md) | why things are the way they are: derivations, measurements, known limitations, decisions settled by measurement |
| [`docs/REALTIME.md`](docs/REALTIME.md) | control-loop timing, realtime scheduling, and deploying to the Jetson |
| [`docs/HANDOVER.md`](docs/HANDOVER.md) | state at the end of the thesis: results, where the data is, open problems, roadmap |
| `tools/*/README.md` | each tool's own instructions (below) |

## What works

- **Simulation** (`pat_simulation`): the chaser and a target on the air-bearing
  table, with real CAD meshes over collision primitives.
  - Configurable table drag, mass and inertia model error, injected wrenches,
    and contact read back as ground truth.
  - A seeded, per-channel sensor model: noise, bias and bias walk, rate, delay
    and dropout. A flight sensor profile ships with it.
  - An arm-torque watchdog, as a real motor driver has.
- **Dual-arm task-space control** (`pat_arm_control`): three laws, each its own
  node type, sharing one node, a safe mode, the reference handling and the
  disturbance feedforward.
  - **NMPC**: constrained receding-horizon control on an acados/HPIPM QP, as a
    multiple-shooting SQP or as iterative linearisation. It enforces joint
    position, velocity and torque limits, soft or hard per group. A failed solve
    falls back to a sticky joint-damping safe mode.
  - **OMPC** (one-step MPC) and **SMC** (sliding mode): closed form, about
    10 µs a tick.
  - Setpoints, previewed trajectories (circle, rectangle), and keyboard
    teleoperation of both arms.
  - A momentum disturbance observer on its own realtime thread, and an
    optional per-joint Kalman filter on the encoders.
  - Allocation-bounded control tick, `SCHED_FIFO`, CPU pinning and `mlockall`,
    all measured on x86-64, aarch64 and the Orin Nano.
- **Base GNC and estimation** (`pat_gnc`): PID station-keeping with direct or EKF
  navigation, and `nav_node`, an IMU-driven error-state EKF. `nav_node` fuses a
  500 Hz IMU, a star tracker and a late relative-navigation fix into
  `/chaser/nav/odom`, which the arms can read in place of motion capture.
- **Evaluation:** `contact_bench` scores any law offline and deterministically,
  and `tools/thesis_eval/` runs the full comparison, live trials included, and
  draws the figures and tables.
- **Live telemetry** (`pat_telemetry` + PlotJuggler).

## Packages

| Package | Role |
|---|---|
| `pat_msgs` | `ThrusterCommand`, `ControlError` messages |
| `pat_rt` | header-only realtime primitives: lock-free mailbox/ring, thread affinity and policy, a periodic waker |
| `pat_sensors` | the seeded sensor noise/bias/delay model, shared by the sim and the benches |
| `pat_platform_description` | shared xacro: the PAT bus and the planar Piper arm, expanded to MJCF at build time |
| `pat_simulation` | the MuJoCo simulation node and viewer: the hardware stand-in |
| `pat_gnc` | base control (PID) and navigation (direct, EKF, IMU EKF); `gnc_node`, `nav_node` |
| `pat_robotics` | per-joint arm PID (the simple baseline) |
| `pat_arm_control` | dual-arm task-space control: `nmpc_node`, `ompc_node`, `smc_node`, `ee_target_publisher`, `ee_teleop_node`, and the benches |
| `pat_telemetry` | merges joint state and torque, publishes each arm's distance from its setpoint |

| Tool (`tools/`) | Does |
|---|---|
| [`thesis_eval`](tools/thesis_eval/README.md) | the controller comparison: study matrix, tuning, live trials, figures and LaTeX tables |
| [`jetson_bench`](tools/jetson_bench/QUICKSTART.md) | timing the controllers on a Jetson against a reference machine, same binary |
| [`nmpc_timing`](tools/nmpc_timing/README.md) | measuring the NMPC loop: live trials and log summaries |
| [`render`](tools/render/README.md) | offscreen renders of the scene |
| [`pinn_datagen`](tools/pinn_datagen/README.md) | offline training-data generation |
| `nav_score`, `observer_score` | scoring helpers for the estimator and observer studies |

`src/PAT_digital_twin-main/` is the RViz digital twin the CAD meshes come from.

## Build

### Docker (recommended)

The container pins every from-source and architecture-specific dependency (ROS
Humble, MuJoCo, acados + HPIPM + BLASFEO), so it builds the same on a dev box,
in CI and on a Jetson. `docker-compose.yml` is the single source of truth;
[`docker/Dockerfile`](docker/Dockerfile) has the stages
(`base → acados / mujoco → ws-base → dev / runtime`).

**One-time setup:**

- If `id -u` isn't `1000`, edit `UID`/`GID` in [`.env`](.env).
- If you've built on the host before, run `rm -rf build install log`.

Then:

```bash
xhost +local:docker                    # let the container open the MuJoCo viewer
docker compose up -d dev               # builds the image on first run, starts it in the background
docker compose exec dev bash           # attach a shell; do this for every terminal
colcon build                           # first time ~10-15 min (deliberately near-serial)
```

The repo is bind-mounted at `/ws`, ROS and the overlay are sourced, and
`build/`/`install/` land on the host (gitignored).

- Use `up -d` + `exec`, not `docker compose run --rm`: `run --rm` tears the
  container down when that one shell exits, killing everything else in it.
- `docker compose down` stops the container.
- VS Code's *"Dev Containers: Reopen in Container"* uses the same service.

**Graphics.** `docker-compose.yml` passes through `/dev/dri` and reserves an
NVIDIA GPU, because software rendering of the CAD meshes is very slow. On a new
machine:

- Check `getent group video render` against `group_add` (`44`, `110`) and edit
  to match.
- Remove the GPU entries if your host has neither.
- Put local tweaks in a gitignored `docker-compose.override.yml`.

`--target runtime` is the headless deployment image: the algorithm packages
only, no `pat_simulation`.

### Native (host)

You need Ubuntu 22.04, ROS 2 Humble, `libeigen3-dev`, a MuJoCo 3.x release under
`~/.mujoco`, and acados `v0.4.2` built from source (the recipe is the `acados`
stage of the Dockerfile).

```bash
source setup.sh                              # project-scoped env; never edit ~/.bashrc for this
colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
source install/setup.bash
```

Override paths with `MUJOCO_DIR=... ACADOS_SOURCE_DIR=... source setup.sh`.

## Run

| Launch (`launch/`) | Brings up |
|---|---|
| `full_stack_nmpc.launch.py` | sim + both arm controllers, chaser **undriven**. Arguments: `law:=nmpc\|ompc\|smc`, `with_targets:=true` (+ `target_pattern:=waypoints\|circle\|rectangle\|teleop`), `with_nav:=true` (+ `sensor_profile:=`, `nav_params:=`), `telemetry:=true`, `plotjuggler:=true`, `visualise:=false`, `with_gnc:=true` |
| `full_stack.launch.py` | sim + GNC (PID) + arm PID (`pat_robotics`) |
| `simulation.launch.py` | the sim only |
| `gnc.launch.py`, `nav.launch.py` | GNC, or the navigator alone, against the sim or hardware |
| `arm_control.launch.py` | the per-joint arm PID only |

```bash
ros2 launch launch/full_stack_nmpc.launch.py with_targets:=true target_pattern:=circle
```

Each arm node loads `config/arm_common.yaml` (shared) and its law's own
`config/<law>.yaml`. Retuning is a restart, never a rebuild:
`params_file:=...`, `common_params_file:=...`. Everything else (setpoints,
teleop, switching law, flight sensing, disturbances, offline scoring) is
walked through in [`docs/TUTORIAL.md`](docs/TUTORIAL.md).

**The committed YAMLs are not the thesis tuning.** The thesis applies
`tools/thesis_eval/tuned.json` on top of them; see
[`docs/HANDOVER.md`](docs/HANDOVER.md).

## Test

```bash
colcon test --packages-select pat_rt pat_sensors pat_gnc pat_robotics pat_simulation pat_arm_control pat_telemetry
colcon test-result --verbose
```

CI (`.github/workflows/ci.yml`) runs this on pushes to `main` and on PRs to it,
and also builds the runtime image for amd64 and arm64. Tests named `DISABLED_*`
are studies, not assertions; [`docs/TUTORIAL.md`](docs/TUTORIAL.md#11-run-the-tests)
shows how to run them.

## Sim-to-real

The algorithm packages (`pat_gnc`, `pat_robotics`, `pat_arm_control`) only see
these topics. To deploy, bring up hardware drivers on the same topics and drop
`pat_simulation`. The full contract, message types included, is in
[`CLAUDE.md`](CLAUDE.md#ros-2-topic-contracts).

| Topic | In simulation | On real hardware |
|---|---|---|
| `/chaser/odom`, `/target/odom` | `pat_simulation` | motion capture driver |
| `/chaser/imu` | `pat_simulation` | IMU driver |
| `/chaser/arm/joint_states` | `pat_simulation` | arm encoder driver |
| `/chaser/arm/torque_command` | `pat_arm_control` → `pat_simulation` | `pat_arm_control` → arm motor driver |
| `/chaser/thruster_command` | `pat_gnc` → `pat_simulation` | `pat_gnc` → thruster driver |
| `/clock` | `pat_simulation` | none (`use_sim_time:=false`) |

## Known limitations

The important ones; the full list, with measurements, is in
[`docs/DESIGN_NOTES.md`](docs/DESIGN_NOTES.md), and the prioritised open work in
[`docs/HANDOVER.md`](docs/HANDOVER.md).

- The real arm's torque limit is unsettled: the controllers assume 0.25 N·m and
  the simulated motors allow ±5–10 N·m.
- The NMPC's hard torque rows go infeasible from about 3× trajectory speed, and
  it falls back to safe mode.
- On the Orin Nano the NMPCs need a cold-start, capped QP to meet 10 ms. That
  setting isn't the committed default yet.
- The disturbance-observer feedforward (`ff_gain`) stays at 0 until encoder
  velocity noise is characterised on hardware.
- GNC gains are still tuned for a 15 kg chaser; the bus is 49 kg.
- `ee_target_publisher` stands in for a mission planner. `IManipulator` is an
  unimplemented interface. `pat_vision` doesn't exist yet.

## Repository layout

```
src/            ROS 2 packages (above)
launch/         top-level launch files (run from the source tree, no rebuild)
docker/         the multi-stage Dockerfile; docker-compose.yml and .env at the root
tools/          evaluation, timing, rendering and data tools (above)
data/           study and live-trial results (summaries in git, per-tick records not)
docs/           tutorial, design notes, realtime, hand-over; assets/thesis/ = figures and tables
setup.sh        environment for a native build
```

## Licence

[Apache-2.0](LICENSE). The AgileX Piper arm meshes and the PAT digital twin
viewer keep their own terms; see [`NOTICE`](NOTICE).
