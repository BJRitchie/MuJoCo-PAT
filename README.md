# MuJoCo-PAT

Planar Air-bearing Table simulator for ISAM GNC and manipulation research.
**Stack:** C++17 · MuJoCo 3 · ROS 2 Humble · Eigen3 · acados/HPIPM

## What works in this release

- Chaser + stationary target on a 2 m × 2 m air-bearing table (MuJoCo)
- Rendezvous: chaser drives to a configurable hold point ahead of the target
- **GNC** — PID controller (`IController`) + direct or EKF navigation (`INavigator`)
- **Base state estimation for flight sensing** — `pat_gnc`'s `nav_node`: an
  IMU-driven error-state EKF on its own realtime thread, fusing a 500 Hz IMU, a
  late star tracker and a late relative-nav fix into `/chaser/nav/odom`, which
  the arm NMPC can read in place of mocap (`with_nav:=true`)
- **Arm control**
  - `pat_robotics` — per-joint PID (`IJointController`)
  - `pat_arm_control` — dual-arm task-space NMPC: planar (x, y, θz) receding-horizon
    control with joint position/velocity/torque limits solved by an acados/HPIPM
    QP, soft (penalised) or hard per constraint group. On a failed or non-finite
    solve it enters a sticky safe mode commanding pure joint damping, so the arm
    slows to rest rather than acting on an untrustworthy plan. Follows either a
    setpoint or a continuous trajectory, scoring each horizon node against the
    reference at its own time (circle and sharp-cornered rectangle shapes from
    `ee_target_publisher`)
  - Keyboard teleoperation of both arms at once (`ee_teleop_node`), world
    frame, through the same trajectory interface
- Arm-torque watchdog in `pat_simulation`: the simulated actuators zero on command
  silence, as a real motor driver's watchdog would, so a dead controller cannot
  leave a torque latched on
- Chaser bus + two planar Agilex-Piper 3R arms, shared between the sim plant and
  the NMPC's internal dynamics model via a `pat_platform_description` xacro
- Real CAD meshes (from the PAT digital twin) rendered over simple collision
  primitives; the primitives stay the sole authority for physics and collision
- Configurable air-bearing table drag (viscous damping + dry friction per planar
  DOF) in `pat_simulation/config/simulation.yaml`
- Live telemetry plotting (`pat_telemetry` + PlotJuggler)

## Packages

| Package | Role |
|---|---|
| `pat_msgs` | `ThrusterCommand`, `ControlError` messages |
| `pat_platform_description` | shared xacro: bus + planar arm, expanded to MJCF at build time |
| `pat_simulation` | MuJoCo sim node + viewer — the hardware stand-in |
| `pat_sensors` | the seeded sensor noise/bias/delay model, shared by the sim and the arm benches |
| `pat_gnc` | PID controller, direct/EKF navigation |
| `pat_robotics` | per-joint arm PID |
| `pat_arm_control` | dual-arm task-space control: one node type per control law (`nmpc_node`, `ompc_node`, `smc_node`), sharing one law-agnostic node and the safe mode, reference and feedforward handling |
| `pat_telemetry` | merges joint state/torque, publishes EE-to-setpoint distance |

`tools/pinn_datagen/` (offline training-data generator, not a ROS package) and
`src/PAT_digital_twin-main/` (RViz digital-twin viewer and CAD source) live
alongside these; see their own READMEs. Architecture rules and conventions for
contributors are in [`CLAUDE.md`](CLAUDE.md), including `pat_arm_control`'s
layout and the recipe for adding a control law alongside the NMPC.

Each arm controller node loads two parameter files, in order:
`config/arm_common.yaml` (what every control law shares: the model's joints and
torque limits, safe mode, the observer, realtime scheduling) and the law's own
file (`config/nmpc.yaml`: the NMPC's horizon, weights, QP, and the per-arm
blocks). The launch files expose them as `common_params_file` and
`params_file`. Both are read at start-up, so a retune or a different law needs a
restart, never a rebuild.

## Docker (recommended)

The container pins every from-source / arch-specific dependency (ROS Humble,
MuJoCo, acados + HPIPM + BLASFEO) so it builds the same on a dev box, in CI, and
on a Jetson. `docker-compose.yml` is the single source of truth; the CLI and VS
Code use it identically. See [`docker/Dockerfile`](docker/Dockerfile) for the
stages (`base → acados / mujoco → ws-base → dev / runtime`).

**One-time:** if `id -u` isn't `1000`, edit `UID`/`GID` in [`.env`](.env).
If you've built on the host before, `rm -rf build install log` (host paths are
baked into those and won't work in the container). Then:

```bash
git clone <this repo> && cd MuJoCo-PAT
xhost +local:docker                    # let the container open the MuJoCo viewer
docker compose up -d dev               # builds the image on first run, starts it in the background
docker compose exec dev bash           # attach a shell
```

Inside you land in `/ws` as your own user, ROS + the overlay auto-sourced. The
whole repo is bind-mounted — `colcon build` writes to `./build` + `./install`
on the host (gitignored). Build and run:

```bash
colcon build                                    # first time (~10-15 min serial)
ros2 launch launch/full_stack_nmpc.launch.py     # sim + dual-arm NMPC (undriven chaser)
# another terminal into the SAME container:  docker compose exec dev bash
```

Use `up -d` + `exec`, not `docker compose run --rm dev bash` — `run --rm`
destroys the container the moment that one shell exits, taking down anything
else running inside it (the launch above included) and any other shell you'd
attached with `exec`. `up -d` starts one persistent, named container
(`mujoco_pat_dev`) that every `exec` reliably attaches to, so you can open as
many terminals into it as you like. `docker compose down` stops it when you're
done; leaving it running is also fine.

Rebuild one package: `colcon build --packages-select pat_arm_control` (`MAKEFLAGS=-j2`
is preset so it won't OOM). Rebuild after editing anything under `src/`
(including YAML configs and xacro models — installed files are copies, and
xacro is expanded to MJCF at build time). Only the top-level `launch/*.py`
files run straight from the source tree and pick up edits immediately.

**VS Code / Cursor:** *"Dev Containers: Reopen in Container"* uses the same
`dev` compose service; [`.devcontainer/`](.devcontainer/devcontainer.json) only
adds the extension set and runs the first `colcon build`.

**Graphics acceleration.** `docker-compose.yml` passes through `/dev/dri` (and
reserves an NVIDIA GPU) so the MuJoCo viewer is hardware-accelerated — with the
CAD meshes, software rendering (Mesa `llvmpipe`) is very slow. Two host-specific
details to check on a new machine:

- `group_add` uses the maintainer's `video`/`render` GIDs (`44`, `110`); check
  yours with `getent group video render` and edit to match.
- If the container won't start because `/dev/dri` or the NVIDIA runtime doesn't
  exist on your host, delete those entries (or override them).

Verify inside the container with `sudo apt-get install -y mesa-utils && glxinfo -B`
— you want `Accelerated: yes`, not `llvmpipe`. On a hybrid-graphics laptop the
`/dev/dri` passthrough is what matters, since the X server usually runs on the
integrated GPU rather than the NVIDIA card.

Other local-machine tweaks (extra mounts, ports) go in a gitignored
`docker-compose.override.yml`.

Other targets: `--target runtime` is the headless Jetson deploy image (algorithm
packages only, no `pat_simulation`); `--target acados` / `--target mujoco` are
just the dependency layers.

## Native build (host)

Needs Ubuntu 22.04 + ROS 2 Humble, `libeigen3-dev`, a MuJoCo 3.x release under
`~/.mujoco`, and acados built from source (see the `acados` stage in
[`docker/Dockerfile`](docker/Dockerfile) for the exact recipe) with
`ACADOS_SOURCE_DIR` pointing at the install prefix.

```bash
cd MuJoCo-PAT
source setup.sh                              # project-scoped env; no ~/.bashrc changes
colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
source install/setup.bash
```

`setup.sh` only affects the current shell. Override paths before sourcing:
```bash
MUJOCO_DIR=/your/path ACADOS_SOURCE_DIR=/your/acados source setup.sh
```

## Run

All launch files take `use_sim_time:=true` by default.

| Launch | Brings up |
|---|---|
| `full_stack.launch.py` | sim + GNC (PID) + arm PID (`pat_robotics`) |
| `full_stack_nmpc.launch.py` | sim + dual-arm NMPC (`pat_arm_control`), chaser **undriven** — `with_gnc:=true` also runs GNC; `with_targets:=true` also runs `ee_target_publisher`; `telemetry:=true` adds `pat_telemetry`; `plotjuggler:=true` also opens PlotJuggler with the saved layout |
| `simulation.launch.py` | MuJoCo sim only |
| `gnc.launch.py` | GNC only (against the sim or real hardware) — choose the EKF with `navigator: "ekf"` in `src/pat_gnc/config/pid.yaml` |
| `arm_control.launch.py` | per-joint arm PID (`pat_robotics`) only |

### Command the arms (task-space NMPC)

With `full_stack_nmpc.launch.py` running, publish a planar end-effector target
(world frame; x, y, and yaw are used). Use `-r 2` (not `--once` — a single
message races DDS discovery and is usually dropped); Ctrl-C once the arm moves:

```bash
ros2 topic pub -r 2 /chaser/arm/left/ee_setpoint geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 0.2, y: 0.4, z: 0.0}, orientation: {w: 1.0}}}'
```

Same for `/chaser/arm/right/ee_setpoint`. With no setpoint each arm holds its
start pose. Swap tuning: `ros2 launch launch/full_stack_nmpc.launch.py params_file:=/path/to/nmpc.yaml`
(the shared settings: `common_params_file:=/path/to/arm_common.yaml`).

Each arm also publishes its measured EE pose on `/chaser/arm/<side>/ee_pose`
(world frame) — useful for eyeballing tracking (`ros2 topic echo`) or seeding
external planners.

`pat_simulation` also mirrors each arm's live `ee_setpoint` onto a cosmetic
marker in the MuJoCo viewer (a magenta sphere for left, cyan for right) — a
purely visual, non-colliding `mocap` body, so you can watch how far the
controller actually is from where it's been told to go. Needs a real X11
display (`xhost +local:docker`); no effect on physics, collisions, or
recorded data either way.

#### Fixed waypoint loop

To exercise both arms without publishing setpoints by hand, run
`ee_target_publisher` — it walks each arm through a loop of known-reachable
poses. By default (`mode: relative`) the waypoints are small planar offsets
from each arm's start pose (read off `/chaser/arm/<side>/ee_pose`), so they are
reachable by construction:

```bash
ros2 launch launch/full_stack_nmpc.launch.py with_targets:=true
# or, against an already-running stack:
ros2 launch pat_arm_control ee_targets.launch.py
```

Edit `src/pat_arm_control/config/ee_targets.yaml` (or pass
`ee_targets_params_file:=...` — NOT `params_file`, which belongs to
`arm_nmpc.launch.py`'s `nmpc.yaml` and would silently take over if the two
collided in `full_stack_nmpc.launch.py`'s shared launch-argument namespace)
for a different set — `mode: absolute` takes world-frame `[x, y, yaw]`
triples directly.

#### Trajectory following

The same publisher can drive both arms round a continuous shape instead, each
from its own start pose:

```bash
ros2 launch launch/full_stack_nmpc.launch.py with_targets:=true target_pattern:=circle
ros2 launch launch/full_stack_nmpc.launch.py with_targets:=true target_pattern:=rectangle
```

It sends a sampled window of the trajectory — 2 s ahead at 10 ms, 20 times a
second — on `/chaser/arm/<side>/ee_trajectory`
(`trajectory_msgs/MultiDOFJointTrajectory`), and the NMPC scores **each node
of its horizon against the reference at that node's own time**, so the
optimiser knows where the target will be rather than only where it is. Any
planner can drive it the same way; the controller never sees the shape. The
reference is evaluated at the stamp of the joint state being solved on, so a
late tick still compares the state with the reference for its own instant.

- **circle** — smooth and feasible (the angular rate ramps in). It shows how
  closely the arm follows a reference it can follow.
- **rectangle** — sharp corners at constant speed, deliberately: the velocity
  turns 90° instantly, which no torque-limited arm can do, so the controller
  has to decide what to give up.

Shapes, sizes and speeds are in `ee_targets.yaml`, every option written out.
`nmpc.yaml`'s `reference_preview: false` turns the look-ahead off — every node
is then scored against the reference *now* — which is the reactive baseline
below.

**What the preview buys**, measured deterministically by `contact_bench`
(`--trajectory circle|rectangle --ab-preview`). The same run fed three ways:
with preview; the window without preview; and today's interface, the current
reference position streamed as a plain `ee_setpoint`:

| tracking error rms | preview | no preview | streamed setpoint |
|---|---|---|---|
| circle (6 cm radius, 8 s lap) | **2.5 mm** | 39.6 mm | 34.7 mm |
| rectangle (12 × 10 cm, 5.5 cm/s) | **4.5 mm** | 42.8 mm | 38.1 mm |

Both baselines mostly *lag* — the EE trails the reference by 32–37 mm —
because this NMPC is tuned for point-to-point moves (terminal cost ×100, a hard
zero-velocity terminal condition) and so follows a moving point like a heavily
damped system. Knowing the future removes the lag. On the rectangle the
difference is visible in *where* the error sits: with preview the EE is inside
the rectangle on 98% of the ticks near a corner — it turns early and cuts each
corner (8.8 mm deep) — where the baselines arrive late and are inside only
about half the time.

**Where it stops working.** Sped up (`--sweep-speed`), the preview keeps a
3–14× advantage up to about 3× the default speed. From about 4× the arm runs
out of torque and solves begin to fail — the warm solve and the cold retry
both hitting the 60-iteration cap, the README's documented infeasibility
signature — and at 6× the preview is the *worst* of the three (183 mm on the
circle, against 69 mm for the streamed setpoint), with tens of Tier 1 entries
and over a hundred safe-mode ticks. The likely mechanism, not yet confirmed:
the torque rows are hard, and chasing a target that fast drives the predicted
joint velocities up until the velocity-dependent torques alone exceed the
0.25 N·m limit at later horizon nodes, leaving no feasible command — and the
preview, chasing hardest, gets there first. So the reference being only in the
cost keeps the *reference* from causing infeasibility, but not the states it
drives the rollout into. At the default speed the rectangle's corners are
infeasible only geometrically (peak 0.076 of 0.25 N·m); the regime where the
solver trades accuracy for its torque limits and still wins clearly is about
3× (`speed: 0.165`).

**It costs less compute than the waypoint loop, not more.** 120 s each,
`run_trial.sh -g -a visualise:=false -a target_pattern:=...`:

| | tick mean | max | p95 | over deadline | QP iters mean / max |
|---|---|---|---|---|---|
| waypoints | 809 µs | 7.84 ms | 1.96 ms | 0.00% | 7.47 / 53 |
| circle | 781 µs | 2.27 ms | 1.69 ms | 0.00% | 6.95 / 8 |
| rectangle | 809 µs | 2.26 ms | 2.02 ms | 0.00% | 7.11 / 14 |

The waypoint loop's expensive ticks are its setpoint *jumps*, each of which
invalidates the warm start; a trajectory the controller can see coming keeps
the last solution a good guess, even through the rectangle's corners.

A window that runs out is held at its last point until a newer `ee_setpoint`
arrives, and the arm node's report counts reference samples that fell outside
the window — a planner that cannot keep up shows there. Each window starts
`window_lookback_s` (0.1 s) in the past, since the controller evaluates it at
its state's stamp, which is always older than the planner's clock.

#### Teleoperation

Drive each arm's target from the keyboard. Bring the stack up with the
publisher in teleop mode, then start the teleop node in a **second terminal**
into the same container:

```bash
ros2 launch launch/full_stack_nmpc.launch.py with_targets:=true target_pattern:=teleop
# second terminal (docker compose exec dev bash):
ros2 run pat_arm_control ee_teleop_node
```

| | +x | −x | +y | −y | ccw | cw |
|---|---|---|---|---|---|---|
| left arm | w | s | a | d | z | x |
| right arm | i | k | j | l | , | . |

Directions are **world frame**. **Tab** toggles active/paused (it starts
paused), **space** held stops both arms, **h** sends both targets home, **[** /
**]** step the speed (0.25×–2× of 5 cm/s and 0.3 rad/s), **Esc** or Ctrl-C
quits. Keys and speeds are in `config/ee_teleop.yaml`
(`--ros-args --params-file ...`).

The node reads which keys are *held* from the X server rather than characters
from the terminal, so an arm moves exactly while its key is down, diagonals and
both arms at once work, and letting go stops it. It needs the X display the
viewer already uses (`xhost +local:docker`), which is why it is not in any
launch file, and it is built only where X11 is available — the headless runtime
image does not have it. Because the X server reports keys typed into *any*
window, it only listens while the terminal it was started from has focus, and
it starts paused.

The teleop node only states intent: it publishes each arm's velocity command on
`/chaser/arm/<side>/ee_teleop` 50 times a second (zero when idle) and a home
request on `ee_teleop_reset`. `ee_target_publisher` owns the target. It keeps
only the **latest** command — nothing queues — and moves the target under a
speed cap, an acceleration ramp and a box around the start pose (+0 to +0.25 m
in x, ±0.12 m in y, ±0.3 rad), slowing ahead of each wall so the target
arrives at rest. Every tick it sends the NMPC the same kind of window as the
shapes: where the target goes if the current command is held, so the
controller sees a key press as a ramp across its whole horizon and a release
as the stop it causes. A command that stops arriving counts as zero after
0.3 s, so a dead teleop node stops the arms; on Ctrl-C it sends zero itself.
Limits are in `ee_targets.yaml`'s `teleop:` block.

Driven from a script in place of the keyboard, headless: both arms move
together in the commanded directions, settle within a millimetre of the
target, stop at the speed and yaw limits and at the walls, return home on
request, and the tick costs the same as following the shapes (838 µs mean,
3.6 ms max, at most 18 QP iterations, no safe-mode entries). The one gap: the
box is the same for both arms, and the corner nearest the bus (small x, y
toward the other arm) is outside the arm's reach — driven there, the right arm
stopped about 2 cm short and held, with no solver trouble.

If nothing moves: check `ros2 node list` shows `/pat_arm_nmpc_left` and
`/pat_arm_nmpc_right`, and `ros2 topic echo /chaser/arm/torque_command` is
non-zero. An empty `ros2 node list` or a `ros2 topic hz` segfault means the DDS
transport is broken — the container needs `--ipc=host --pid=host` (above).

### Control laws (NMPC, OMPC, SMC)

Three task-space laws drive the arms, each its own node type, so the choice is
which executable runs and never a rebuild:

| Law | Node | What it is |
|---|---|---|
| NMPC | `nmpc_node` | the constrained receding-horizon controller above |
| OMPC | `ompc_node` | one-step-ahead MPC (Shi et al. 2017, Eq. 38): predicts the task-space error one step `Ts` ahead and minimises it in closed form |
| SMC | `smc_node` | sliding mode (Shi et al. 2017, Eq. 26/27): drives `σ = ė + Λe` to zero through a boundary layer, then slides to the target |

```bash
ros2 launch launch/full_stack_nmpc.launch.py law:=ompc    # or smc, or nmpc (default)
ros2 launch pat_arm_control arm_smc.launch.py              # just the arm nodes
```

Each law has its own YAML (`config/ompc.yaml`, `config/smc.yaml`) beside the
shared `arm_common.yaml`, and logs as `pat_arm_<law>[side]`. The nodes only touch
their own joints, so different laws on different arms run together (a launch file
with one `arm_<law>.launch.py` include per side); two laws on the same arm fight
over `/chaser/arm/torque_command`.

OMPC and SMC are ports of VORTEX's `armOMPController` and
`armSlidingModeController`, planar: the task is `[x, y, θz]` rather than
VORTEX's `(x, y, z)` position, and the weights and gains are `[x, y, θz]`
triples. Both are closed-form (no solver, no horizon, nothing carried between
ticks), cost about 10 µs a tick against the NMPC's ~800 µs, and treat the torque
limit as a clamp, not a constraint.

**Where they differ from VORTEX.**
- *SMC signs.* VORTEX's SMC returns `-tau_joints` including the `+Cv` term and
  writes `tau_star = -Λ·z2 + a_d - h' - ρ·sat(σ/ε)`: with `z = p_d - p` no overall
  sign makes that a stable sliding surface. The port derives the law instead
  (`xdd* = a_d + Λ·ė + ρ·sat(σ/ε)`, `τ = Jᵀ·L·(xdd* − J̇q̇) + Cv`, derivation in
  `arm_smc.h`), and the closed-loop tests are the check: it converges, and the
  same law negated diverges.
- *SMC `ρ`.* The robustness gain uses `|v_ee|` where VORTEX's `(z2 + v_d)` is
  `2·v_d − v_ee`; `H_g⁻¹` is exact rather than damped by `Hg_damping`; the force
  bound `tau_bound` defaults to the largest model torque limit, not 100.
- *OMPC defaults.* VORTEX's `Q = R = 0` make the gain matrix singular (garbage
  torque), so the shipped defaults are the ones its scenario used (`Q = 1e5`,
  `R = 1`, `Ts = 1`), and a weight pair that is zero on an axis is refused.
  `H_g⁻¹Jᵀ` comes from a Cholesky solve, not a plain inverse.

**Scored offline against the NMPC** with `contact_bench --law nmpc|ompc|smc
--trajectory circle|rectangle`: one deterministic scenario, a 6 cm circle (8 s
period) or a 12 × 10 cm rectangle, exact measurements, no observer. Mean
tracking error in mm:

| | NMPC | OMPC | SMC |
|---|---|---|---|
| circle, 1× | 2.02 | 1.01 | 0.84 |
| circle, 3× | 22.5 | 14.3 | 49.3 |
| rectangle | 3.73 | 19.8 | 3.84 |

- OMPC beats the NMPC on the smooth circle (1×: 1.01 vs 2.02 mm; 3×: 14.3 vs
  22.5 mm), but has no look-ahead, so the rectangle's corners cost it: 19.8 vs
  3.73 mm, trailing the reference by 14.8 mm along-track.
- SMC tracks the 1× circle best (0.84 mm) and the rectangle as well as the NMPC,
  but it rails the 0.25 N·m limit on about 6000 joint-ticks even at 1×, and at 3×
  it falls apart (49.3 mm, peak 150 mm). The switching gain pushes the command to
  the limit, so the behaviour is close to bang-bang; its `ρ` and `ε` have not
  been tuned for this arm.
- The NMPC alone is constrained: its torque peak is 0.064 N·m on the circle and
  it never rails.
- These are single runs with perfect state. No noise, observer or live stack
  was involved, so they are a first comparison, not a ranking. The full
  comparison is in [`tools/thesis_eval/`](tools/thesis_eval/README.md). It
  covers both NMPC formulations, steps, speed, disturbance, model error, noise,
  the base-state EKF, the disturbance observer, joint constraints, sensitivity
  and timing, with every law tuned by one rule.

Live, each law ran against the simulation with the circle publisher for 20 to 40
seconds with no safe-mode entries, and `run_trial.sh -l ompc|smc|nmpc` times any of
them. Timed for 300 s each on mains with the `performance` governor (circle,
headless, 100 Hz, ~29,600 ticks per arm), no law overran the 10 ms period or
skipped one: the NMPC's tick averaged 825 to 835 µs (worst 5.4 ms, about 7 QP
iterations), OMPC's 9 to 11 µs (worst 0.14 ms) and SMC's 10 to 12 µs (worst
0.8 ms).

### The viewer

| Input | Action |
|---|---|
| Left-drag | rotate camera |
| Right-drag / scroll | zoom |
| `C` | toggle collision geometry (semi-transparent magenta) and the EE-site markers, both hidden by default |
| `Space` | pause / resume rendering (physics keeps running) |
| `Esc` / `Q` | close the window |

For a headless run, add `visualise: false` under `pat_simulation.ros__parameters`
in `src/pat_simulation/config/simulation.yaml` (then rebuild).

### Simulation parameters

`src/pat_simulation/config/simulation.yaml` also holds the initial arm pose
(`initial_arm_qpos`) and the air-bearing table drag on the chaser and target,
per planar DOF `[x, y, yaw]`:

```yaml
chaser_damping:      [0.05, 0.05, 0.02]   # viscous
chaser_frictionloss: [0.0, 0.0, 0.0]      # dry / Coulomb
target_damping:      [0.01, 0.01, 0.005]
target_frictionloss: [0.0, 0.0, 0.0]
```

The platforms never contact the table geometry (gravity is off and they sit in a
different collision group), so these joint terms are the only drag they feel.
`pat_arm_control`'s internal model has no such drag, so raising them appears to the
controller as unmodelled disturbance.

### Imperfect measurements

The algorithm packages see MuJoCo's exact state by default. That is the right
default — every figure in "Settled by measurement" and "Realtime readiness" was
taken against exact measurements, so none of them apply to a run with any of
this switched on — but it is not what a spacecraft has, and nothing can be
validated as an estimator against perfect inputs.

`air_bearing_table.xacro` declares a flight-representative suite on the existing
`chaser_imu` site: `accelerometer`, `gyro`, `framequat` (the star tracker's
analogue) and `framepos` (the relative-navigation stand-in; not a flight sensor).
`pat_simulation`'s `SensorModel` then corrupts each published channel by as much
as `simulation.yaml` asks for. MuJoCo cannot do this itself — `mjModel.sensor_noise`
exists in 3.7 but there is no `mjENBL_SENSORNOISE` to switch it on.

Each of the 27 channels takes eight fields, applied in this order: `scale_error`,
`bias`, `bias_walk_std` (per √s), `noise_std`, `quantisation`, `rate_hz` (the
sensor's own update rate), `dropout_prob`, `delay_s`. All default to zero, which
is an exact pass-through — bit-for-bit, asserted by
`SensorModelPerfect.ZeroConfigIsBitForBitIdentity`, which also checks that a
perfect channel never draws from the RNG.

```yaml
sensor_seed: 20251014
sensors:
  star_yaw: {noise_std: 0.0017, rate_hz: 5.0, delay_s: 0.02}
```

Each channel derives its stream from the seed **and its own name**, so switching
one channel's noise on leaves every other channel's realised sequence untouched.
That is what makes an A/B run between two configs mean anything, and it is why
the seed is a name hash rather than a registration index. The node logs one line
at startup: `baseline` when only the pre-existing gyro noise is present, and a
WARN naming every imperfect channel otherwise.

One channel ships non-zero: `imu_gyro_z.noise_std: 0.005`, because `/chaser/imu`
has always carried that much noise and `pat_gnc`'s navigator consumes it. This
was the `imu_noise_std` parameter, now folded into the channel it always meant.

The accelerometer carries MuJoCo's real proper acceleration. With gravity
disabled there is no 1 g term to remove, which is also true of a real IMU in
free fall. `pat_gnc`'s IMU-driven navigator integrates it.

**Time-based settings are in seconds, whatever the publish rate.** `delay_s`,
`rate_hz` and `bias_walk_std` are counted in calls of the channel, so each
channel is built with the period it is actually advanced at: the IMU's for the
`imu_*` channels, the publish period for the rest
(`SensorModelPeriod.TimeSettingsMeanSecondsWhateverTheCallRate`). `/chaser/imu`
publishes from the physics loop at `imu_rate_hz` (default `pub_rate_hz`, up to
the 500 Hz physics rate), so the IMU can run fast while odometry and joint
states stay at the rate the arm NMPC is matched to.

**A flight profile** ships as an overlay: `config/sensors_flight.yaml`, loaded
on top of `simulation.yaml` with `sensor_profile:=`. A 500 Hz IMU with biases
and bias walk, a 5 Hz star tracker 100 ms late, a 2 Hz relative-nav fix 200 ms
late, and ground truth switched on. It has no position dropout, deliberately:
the sensor model drops `nav_x` and `nav_y` independently, which would produce
fixes with one fresh coordinate and one stale one — something a real sensor,
which loses the whole fix, never emits.

### Disturbances

Four mechanisms, all off by default:

| mechanism | how | known/stored exactly? |
|---|---|---|
| table drag | `chaser_damping` / `_frictionloss` above | yes, but not per-tick |
| model error | `mass_scale_bodies` / `_factors` — scales scene mass **and** inertia | yes |
| external wrench | `disturbance.<body>.*` → `xfrc_applied` | **yes, per tick** |
| contact | drive an arm into the target | no — read it back instead |

The external wrench is the instrument for scoring an observer, because it is the
only disturbance whose value is known per tick: `step`, `sinusoid` (phase starts
at zero, so switching on is not secretly a step) or `random_walk` (per axis, so
an axis left at zero stays exactly zero).

```yaml
disturbance:
  chaser: {type: "step", fx: 0.5, start_s: 2.0, duration_s: 5.0}
```

Mass scaling applies to the **scene only** — `pat_arm_control`'s own MJCF is
untouched — so the controller's model becomes genuinely wrong rather than merely
coarse, which is the realistic ISAM case. Mass and inertia scale together, as a
density change.

Contact force cannot be commanded, so it is read back instead:
`publish_ground_truth: true` publishes `/sim_only/ground_truth` with MuJoCo's
exact `qfrc_constraint` (nv entries) plus the wrench actually applied. The
`/sim_only/` prefix is a contract, not decoration — no hardware driver can ever
publish it, so nothing that has to run on the Jetson may subscribe to it.

Two facts worth knowing before measuring against any of this, both pinned by
tests:

- `mj_step` evaluates the dynamics *before* integrating, and under this model's
  RK4 integrator the last internal evaluation is an intermediate stage — so
  sensor data read straight after a step matches no particular instant and
  disagrees with the yaw joint's own velocity by about 6%. `publish()` calls
  `refreshSensors()` (one `mj_forward`) so the IMU and the odometry describe the
  same instant; otherwise an estimator reads the mismatch as a real disturbance.
  That extra forward call does **not** perturb the trajectory, contact included,
  despite rewriting `qacc_warmstart`
  (`SceneSensors.RefreshingSensorsDoesNotPerturbTheTrajectory`).
- The MJCF's own all-zero arm pose **self-collides** at the real arm mount, so a
  sim left at the model default starts with contact forces already acting —
  about 0.05 m/s² on the accelerometer. `initial_arm_qpos` exists for this
  reason, and any test needing an undisturbed chaser has to set it.

### Live telemetry

```bash
ros2 launch launch/full_stack_nmpc.launch.py with_targets:=true telemetry:=true plotjuggler:=true
```

`pat_telemetry` publishes `/chaser/telemetry/joint_states` (position, velocity
and torque merged by joint name) and `/chaser/telemetry/ee_distance/{left,right}`
(planar distance from each end effector to its setpoint). PlotJuggler opens with
the layout in `src/pat_telemetry/config/telemetry.xml` — joint torque / position /
velocity, base odometry (the free-floating base's velocity is the disturbance
from arm reaction), and EE tracking distance. It still asks you to confirm the
streaming plugin and the topic list on each start; the delay before it opens is
the `TimerAction` period in `launch/full_stack_nmpc.launch.py`. To run PlotJuggler
yourself: `ros2 run plotjuggler plotjuggler --layout <path to telemetry.xml>`.
PlotJuggler is installed in the `dev` image only.

## Test

```bash
colcon test --packages-select pat_rt pat_sensors pat_gnc pat_robotics pat_simulation pat_arm_control pat_telemetry
colcon test-result --verbose
```

`pat_arm_control`'s suite is the one worth knowing about, since it asserts things
that are otherwise invisible until the arm misbehaves. It links the algorithm lib
only (no ROS, no launch) and checks the prediction model against MuJoCo's own
forward dynamics at a known state: that the generalised inertia reduction is
symmetric positive-definite and its damped inverse is not over-damped, that the
rollout integrator advances position by `Ts·v + Ts²/2·a`, that both the task-space
and joint rows of the augmented `A`/`B` reproduce the plant's one-step response
and respond to control, that every model joint gets its MJCF range, that the
derived trust region matches the reachable wrench, that the QP's hard bounds hold
exactly while its stages stay dynamically consistent, and that the soft
constraints are idle inside the limits but absorb a violation outside them.

It also covers safe mode (the damping command is dissipative, finite even when the
measured velocity is not, within the torque limits, stable at the control rate, and
sticky until the solver recovers) and the soft/hard constraint switch (the soft-row
layout matches what the solver was built with for every flag combination, a hard box
with an out-of-box `x0` fails while a soft one tolerates it, and the relax-to-contain
guard makes it solvable again without moving the pin).

Two `DISABLED_` tests are experiments rather than assertions, excluded from CI:

```bash
./build/pat_arm_control/test_pat_arm_control --gtest_also_run_disabled_tests \
    --gtest_filter='DISABLED_ConstraintStudy.*' 2>&1 | grep -v 'ArmNMPC profile'
```

`Ladder` prints a soft-vs-hard comparison across scenarios (availability, longest
safe-mode run, realised violation, guard-relax fraction, per-tick timing, HPIPM
status histogram); `BoxIsActuallyEnforced` prints what the QP plans for a joint
parked outside its limit, which is how the rollout-clamp problem was found. The
profile line is filtered out because it interleaves with the table.

## Sim-to-real

`pat_simulation` (MuJoCo) publishes `/chaser/odom`, `/chaser/imu`,
`/target/odom`, `/chaser/arm/joint_states` and subscribes to
`/chaser/thruster_command`, `/chaser/arm/torque_command` — exactly the topics a
real hardware driver stack would use. The algorithm packages (`pat_gnc`,
`pat_robotics`, `pat_arm_control`) only ever see those topic names.

To deploy: bring up hardware driver nodes on the same topics and drop
`pat_simulation` (the `runtime` container image does exactly this —
`--packages-skip pat_simulation`). The algorithm packages deploy unchanged.

| Topic | In simulation | On real hardware |
|---|---|---|
| `/chaser/odom` | `pat_simulation` | motion capture driver |
| `/chaser/imu` | `pat_simulation` | IMU driver |
| `/target/odom` | `pat_simulation` | motion capture driver |
| `/chaser/arm/joint_states` | `pat_simulation` | arm encoder driver |
| `/chaser/thruster_command` | `pat_simulation` | thruster driver |
| `/chaser/arm/torque_command` | `pat_simulation` | arm motor driver |

## Known limitations and future work

Standing debt in the current implementation — open items a contributor would
otherwise have to rediscover. None are regressions.

### Elsewhere

- **`IManipulator` (FK/IK/Jacobian) is an unimplemented interface.**
  `pat_robotics/include/pat_robotics/i_manipulator.hpp` declares it and nothing
  implements it. The NMPC takes its kinematics from MuJoCo directly, so nothing
  depends on it yet.
- **`ee_target_publisher` is a stand-in** — waypoints, fixed shapes, or
  keyboard teleop. A mission planner publishing `/chaser/arm/<side>/ee_trajectory`
  is the intended replacement; the topic contract already accommodates it.
- **The teleop box is the same for both arms**, so its corner nearest the bus is
  out of reach (the arm stops ~2 cm short). Mirrored per-arm bounds would fix it.
- **PID gains and `planar_dynamics.hpp` are still tuned for a 15 kg chaser**,
  where the modelled bus is 49.22 kg.
- Trajectory tracking in NMPC 
- Define trajectory 
- Sliding Mode Control and OMPC ports from VORTEX as baseline comparisons 
- EKF/Observer implementation 
  - Consider a disturbance observer for unmodelled disturbances?

## Phase roadmap

| Phase | Features |
|---|---|
| MVP | Rendezvous · PID GNC · direct navigation · scaffold interfaces |
| Phase 2 (in progress) | EKF navigation · dual-arm task-space NMPC (acados QP) · GNC retune for the real bus mass · additional scenarios · target tumbling |
| Phase 3 | SQP NMPC tuning and realtime hardening · mission/teleop node for setpoints · `pat_vision` CV pipeline · Jetson deployment |
