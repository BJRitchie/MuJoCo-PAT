# Tutorial: from a fresh clone to a scored controller

A guided first session with MuJoCo-PAT. Work through it in order: each step
builds on the one before. It assumes a Linux host with Docker and an X display.
Without a display, the steps still work headless (set `visualise:=false`), except
teleop.

By the end you will have run the simulator with both arms under NMPC, driven
them through setpoints, trajectories and the keyboard, switched control law,
made the simulation harder, scored a controller offline, and run the tests.

Background reading, in order of usefulness: [`README.md`](../README.md) (what
exists), [`CLAUDE.md`](../CLAUDE.md) (the rules and the extension recipes),
[`DESIGN_NOTES.md`](DESIGN_NOTES.md) (why things are the way they are).

---

## 1. Bring up the container and build

```bash
git clone git@github.com:BJRitchie/MuJoCo-PAT.git && cd MuJoCo-PAT
id -u                                  # if not 1000, edit UID/GID in .env
xhost +local:docker                    # let the container open the MuJoCo viewer
docker compose up -d dev               # builds the image the first time (acados from source: a while)
docker compose exec dev bash           # a shell inside; use this for EVERY terminal
colcon build                           # ~10-15 min the first time, serial on purpose
```

Inside the container you are in `/ws` (the repo, bind-mounted) as your own user,
with ROS and the overlay sourced. `build/` and `install/` land in the repo on the
host and are gitignored.

Rebuild after editing anything under `src/`, YAML and xacro included. Installed
files are copies, and xacro is expanded to MJCF at build time. Only the
top-level `launch/*.py` files run straight from the source tree. One package:
`colcon build --packages-select pat_arm_control`.

If the container won't start, the usual cause is the GPU passthrough in
`docker-compose.yml` (`/dev/dri`, the NVIDIA reservation, the `video`/`render`
GIDs); see the README's "Docker" section.

## 2. Run the stack

```bash
ros2 launch launch/full_stack_nmpc.launch.py
```

This starts the MuJoCo simulator (`pat_simulation`) and one NMPC node per arm
(`pat_arm_nmpc_left`, `pat_arm_nmpc_right`). The chaser floats undriven: the arm
controllers model a free-floating base, so GNC station-keeping is off by default
and should stay off while the arms are controlled.

With no setpoint each arm holds its start pose. In a second terminal
(`docker compose exec dev bash`), check that things are alive:

```bash
ros2 node list                                 # /pat_simulation, /pat_arm_nmpc_left, /pat_arm_nmpc_right
ros2 topic hz /chaser/arm/joint_states         # ~100 Hz
ros2 topic echo /chaser/arm/left/ee_pose       # the measured end-effector pose, world frame
```

An empty `ros2 node list`, or `ros2 topic hz` segfaulting, means DDS transport
is broken. The container needs `network_mode`, `ipc` and `pid` all set to `host`,
which `docker-compose.yml` already does; don't use `docker compose run`.

**The viewer.** Left-drag rotates, right-drag/scroll zooms, `C` shows the
collision geometry and EE markers, `Space` pauses rendering (the physics keeps
running), `Esc` closes it.

## 3. Send a setpoint

Publish a planar end-effector target (world frame; x, y and yaw are used). Use
`-r 2`, not `--once`: a single message races DDS discovery and is usually
dropped. Ctrl-C once the arm moves.

```bash
ros2 topic pub -r 2 /chaser/arm/left/ee_setpoint geometry_msgs/msg/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 0.2, y: 0.4, z: 0.0}, orientation: {w: 1.0}}}'
```

The same works for `/chaser/arm/right/ee_setpoint`. The viewer shows each arm's
live setpoint as a marker (magenta for left, cyan for right), a purely visual
body that doesn't touch the physics, so you can see how far the arm is from where
it was told to go.

If nothing moves, check that `ros2 topic echo /chaser/arm/torque_command` is
non-zero.

## 4. Run a waypoint loop

`ee_target_publisher` is a stand-in mission node. Its default mode walks each arm
through small offsets from its start pose, which are reachable by construction:

```bash
ros2 launch launch/full_stack_nmpc.launch.py with_targets:=true
# or, against an already-running stack:
ros2 launch pat_arm_control ee_targets.launch.py
```

The waypoints are in `src/pat_arm_control/config/ee_targets.yaml`
(`mode: absolute` takes world-frame `[x, y, yaw]` triples). To use your own file,
pass `ee_targets_params_file:=...`, **not** `params_file`, which belongs to the
controller and would silently take over.

## 5. Follow a trajectory

The same publisher can drive both arms round a continuous shape, each from its
own start pose:

```bash
ros2 launch launch/full_stack_nmpc.launch.py with_targets:=true target_pattern:=circle
ros2 launch launch/full_stack_nmpc.launch.py with_targets:=true target_pattern:=rectangle
```

- **circle**: smooth and feasible (the angular rate ramps in). It shows how
  closely the arm follows a reference it *can* follow.
- **rectangle**: sharp corners at constant speed, deliberately. The velocity
  turns 90° instantly, which no torque-limited arm can do, so the controller has
  to decide what to give up.

The publisher sends a sampled window of the trajectory (2 s ahead at 10 ms, 20
times a second) on `/chaser/arm/<side>/ee_trajectory`
(`trajectory_msgs/MultiDOFJointTrajectory`). The NMPC scores **each horizon node
against the reference at that node's own time**, so it knows where the target
will be, not only where it is. It evaluates the window at the stamp of the joint
state it is solving on, so a late tick still compares like with like. Any
planner can drive it this way; the controller never sees the shape.

Shapes, sizes and speeds are in `ee_targets.yaml`. Setting
`reference_preview: false` in `nmpc.yaml` turns the look-ahead off, which is the
reactive baseline. What the preview buys (roughly 10× on both shapes) and where
it stops working (past about 3× speed) are in
[`DESIGN_NOTES.md`](DESIGN_NOTES.md#trajectory-preview-what-it-buys).

A window that runs out is held at its last point until a newer `ee_setpoint`
arrives. The arm node's report counts reference samples that fell outside the
window, so a planner that can't keep up shows there.

## 6. Drive with the keyboard

Bring the stack up with the publisher in teleop mode, then start the teleop node
in a **second terminal** into the same container:

```bash
ros2 launch launch/full_stack_nmpc.launch.py with_targets:=true target_pattern:=teleop
# second terminal:
ros2 run pat_arm_control ee_teleop_node
```

| | +x | −x | +y | −y | ccw | cw |
|---|---|---|---|---|---|---|
| left arm | w | s | a | d | z | x |
| right arm | i | k | j | l | , | . |

Directions are **world frame**. Other keys:

- **Tab** toggles active/paused. It starts paused.
- **Space**, held, stops both arms.
- **h** sends both targets home.
- **[** and **]** step the speed, from 0.25× to 2× of 5 cm/s and 0.3 rad/s.
- **Esc** or Ctrl-C quits.

The keys are in `config/ee_teleop.yaml`.

The node reads which keys are *held* from the X server, so diagonals and both
arms at once work, and letting go stops the arm. That is why it needs the
display and isn't in any launch file. It only listens while its own terminal has
focus.

It publishes intent only: a velocity on `/chaser/arm/<side>/ee_teleop` at
50 Hz. `ee_target_publisher` owns the target. It keeps only the **latest**
command and moves the target under a speed cap, an acceleration ramp and a box
around the start pose (the `teleop:` block of `ee_targets.yaml`). Each tick it
sends the NMPC a window predicting where the target goes if the command is held.
A command that stops arriving counts as zero after 0.3 s.

Known gap: the box is the same for both arms, so its corner nearest the bus is
out of reach. The arm stops about 2 cm short and holds.

## 7. Switch control law

Three task-space laws are available, each its own node type:

| Law | Executable | What it is |
|---|---|---|
| NMPC | `nmpc_node` | constrained receding-horizon control, acados/HPIPM QP. `nmpc.yaml`'s `full_nonlinear: true` is the multiple-shooting SQP ("SQP-NMPC" in the thesis); `false` is iterative linearisation ("LMPC") |
| OMPC | `ompc_node` | one-step-ahead MPC, closed form |
| SMC | `smc_node` | sliding mode, closed form |

```bash
ros2 launch launch/full_stack_nmpc.launch.py law:=smc with_targets:=true target_pattern:=circle
ros2 launch pat_arm_control arm_ompc.launch.py      # just the arm nodes, against a running sim
```

Each node loads two YAML files: `config/arm_common.yaml` (shared by every law)
and its own `config/<law>.yaml`. To try different tuning, copy a file and pass
`params_file:=/path/to/copy.yaml` (or `common_params_file:=...`). That needs a
restart, never a rebuild.

**The committed YAMLs are not the thesis tuning.** The thesis results use
`tools/thesis_eval/tuned.json`'s overrides on top of them; see
[`HANDOVER.md`](HANDOVER.md).

Different laws on different arms run together, because messages are matched by
joint name. Two laws on the same arm fight over the torque topic.

## 8. Watch it live

```bash
ros2 launch launch/full_stack_nmpc.launch.py with_targets:=true telemetry:=true plotjuggler:=true
```

`pat_telemetry` publishes `/chaser/telemetry/joint_states` (position, velocity
and torque merged by joint name) and `/chaser/telemetry/ee_distance/{left,right}`
(planar distance from each end effector to its setpoint). PlotJuggler opens with
the layout in `src/pat_telemetry/config/telemetry.xml`. Confirm the streaming
plugin and topic list when it asks. PlotJuggler is in the `dev` image only.

Each arm node also logs a timing report once a second: tick time, deadline
misses, QP iterations. [`tools/nmpc_timing/README.md`](../tools/nmpc_timing/README.md)
explains how to read it.

## 9. Make the simulation harder

By default the controllers see MuJoCo's exact state on a near-frictionless
table. Everything below is in `src/pat_simulation/config/simulation.yaml`
(rebuild after editing) and is off by default.

**Table drag.** Viscous damping and dry friction per planar DOF, `[x, y, yaw]`:

```yaml
chaser_damping:      [0.05, 0.05, 0.02]   # viscous
chaser_frictionloss: [0.0, 0.0, 0.0]      # dry / Coulomb
```

The controller's internal model has no drag, so it appears as an unmodelled
disturbance.

**Model error.** `mass_scale_bodies` / `mass_scale_factors` scale the *scene's*
link mass and inertia. The controller's own MJCF is untouched, so its model
becomes genuinely wrong.

**A known external wrench.** This is the only disturbance whose value is known
per tick, so it's the one to score an observer against. Types are `step`,
`sinusoid` or `random_walk`:

```yaml
disturbance:
  chaser: {type: "step", fx: 0.5, start_s: 2.0, duration_s: 5.0}
```

**Contact.** Drive an arm into the target. Contact force can't be commanded, so
read it back: `publish_ground_truth: true` publishes `/sim_only/ground_truth`.
Nothing that runs on hardware may subscribe to a `/sim_only/` topic.

**Imperfect sensors.** Every published channel (27 of them) can be given scale
error, bias, bias walk, noise, quantisation, its own update rate, dropout and
delay. All of them default to an exact pass-through. Each channel's noise stream
is seeded from `sensor_seed` and the channel's own name, so changing one channel
leaves the others' noise untouched:

```yaml
sensor_seed: 20251014
sensors:
  star_yaw: {noise_std: 0.0017, rate_hz: 5.0, delay_s: 0.02}
```

**Flight sensing, end to end.** This is the realistic case the thesis'
estimator studies ran. A flight sensor profile (500 Hz IMU with biases, a 5 Hz
star tracker, a late relative-navigation fix) goes in place of motion capture,
and `pat_gnc`'s `nav_node` fuses it with an IMU-driven EKF into
`/chaser/nav/odom`, which the arms then read:

```bash
ros2 launch launch/full_stack_nmpc.launch.py with_targets:=true with_nav:=true \
  sensor_profile:=$(ros2 pkg prefix pat_simulation)/share/pat_simulation/config/sensors_flight.yaml \
  nav_params:=$(ros2 pkg prefix pat_gnc)/share/pat_gnc/config/nav_flight.yaml
```

Add `joint_filter: kalman` in `arm_common.yaml` to also filter the encoders.
Two facts are worth knowing before you measure anything: the IMU and odometry
are refreshed to the same instant after every step, and the MJCF's all-zero arm
pose self-collides, which is why `initial_arm_qpos` exists. Both are explained in
the comments in `simulation.yaml` and pinned by tests.

## 10. Score a controller offline

Live runs are realistic but noisy: run-to-run variance swamps small
differences. `contact_bench` runs the same plant, controller and sensor models
in one process, with no ROS and no wall clock, so a run is **deterministic** and
an A/B comparison means something.

```bash
ros2 run pat_arm_control contact_bench --help
ros2 run pat_arm_control contact_bench --law nmpc --trajectory rectangle --base-damping 0
ros2 run pat_arm_control contact_bench --law smc  --trajectory circle    --base-damping 0
ros2 run pat_arm_control contact_bench --law nmpc --trajectory circle --ab-preview   # preview on/off
ros2 run pat_arm_control contact_bench --law nmpc --trajectory rectangle \
    --set nmpc.full_nonlinear=false --set qp.max_iter=20                          # any YAML key
ros2 run pat_arm_control contact_bench --law nmpc --trajectory rectangle \
    --state-source ekf --seed 1 --summary-csv /tmp/run.csv                        # flight sensing, one CSV row
```

It always scores against plant truth, never against the state the controller was
told. `--base-damping 0` is the frictionless table every thesis study used.
The metric columns are defined in `src/pat_arm_control/src/bench/metrics.{h,cpp}`
and listed in [`tools/thesis_eval/README.md`](../tools/thesis_eval/README.md#metrics).

To rerun the thesis' whole comparison (every law across every scenario, cached,
then figures and LaTeX tables), follow [`tools/thesis_eval/README.md`](../tools/thesis_eval/README.md).
`nmpc_bench` measures the QP alone (NMPC only).

## 11. Run the tests

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo -DBUILD_TESTING=ON
colcon test --packages-select pat_rt pat_sensors pat_gnc pat_robotics pat_simulation pat_arm_control pat_telemetry
colcon test-result --verbose
```

CI runs exactly this on every PR to `main`.

`pat_arm_control`'s suite is the one to know, because it asserts things that are
otherwise invisible until the arm misbehaves. It links only the algorithm
library, with no ROS. It checks:

- the prediction model against MuJoCo's own forward dynamics;
- that the QP's hard bounds hold and its soft constraints are idle inside the
  limits;
- that safe mode is dissipative and sticky;
- that the control tick doesn't allocate more than it should;
- that the reference path with no trajectory is bit-identical to a static
  setpoint.

Tests prefixed `DISABLED_` are experiments, not assertions, and are excluded from
CI. They print studies:

```bash
./build/pat_arm_control/test_pat_arm_control --gtest_also_run_disabled_tests \
    --gtest_filter='DISABLED_ConstraintStudy.*' 2>&1 | grep -v 'ArmNMPC profile'
```

## 12. Where to go next

- **Add a control law, controller, navigator, scenario or arm joint:** the
  recipes are in [`CLAUDE.md`](../CLAUDE.md#extension-patterns). `ArmOMPC` and
  `ArmSMC` are the worked examples of a closed-form law.
- **Change a constraint, a QP setting or the observer gain:** read
  [`DESIGN_NOTES.md`](DESIGN_NOTES.md#settled-by-measurement--dont-redo-these)
  first. Several of these were settled by measurement, and CLAUDE.md lists the
  tests to rerun.
- **Deploy to a Jetson:** [`REALTIME.md`](REALTIME.md), then
  [`tools/jetson_bench/QUICKSTART.md`](../tools/jetson_bench/QUICKSTART.md).
- **Pick up an open problem:** [`HANDOVER.md`](HANDOVER.md).
