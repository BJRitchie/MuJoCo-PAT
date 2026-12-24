# Design notes

The engineering record behind the current code and defaults: how each component
was derived, what was measured, the limitations that are known, and the
decisions that were settled by measurement and should not be relitigated
without new evidence. The README says what the software does and
[`TUTORIAL.md`](TUTORIAL.md) how to drive it; this file says *why it is the way
it is*. Realtime and Jetson timing are in [`REALTIME.md`](REALTIME.md), and the
thesis' controller comparison in
[`tools/thesis_eval/README.md`](../tools/thesis_eval/README.md).

Most numbers below were measured on the **shipped** YAML, before the thesis'
`tools/thesis_eval/tuned.json` overrides existed; where they conflict, the
thesis_eval README's "Findings" are the more recent.

**Contents**

- [Control laws: the OMPC and SMC ports](#control-laws-the-ompc-and-smc-ports)
- [Trajectory preview: what it buys](#trajectory-preview-what-it-buys)
- [Simulation: sensors and disturbances](#simulation-sensors-and-disturbances)
- [What the test suite asserts](#what-the-test-suite-asserts)
- [NMPC formulation: known limitations](#nmpc-formulation-known-limitations)
- [OMPC and SMC: known limitations](#ompc-and-smc-known-limitations)
- [Disturbance observer](#disturbance-observer)
- [Base state estimator](#base-state-estimator-nav_node)
- [Settled by measurement — don't redo these](#settled-by-measurement--dont-redo-these)

## Control laws: the OMPC and SMC ports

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
  comparison is in [`tools/thesis_eval/`](../tools/thesis_eval/README.md). It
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

## Trajectory preview: what it buys

The NMPC scores each horizon node against the reference at that node's own
time (`reference_preview: true`, the default). How the window is sent is in
[`TUTORIAL.md`](TUTORIAL.md#5-follow-a-trajectory).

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
both hitting the 60-iteration cap, the documented infeasibility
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

**Teleop costs the same.** Driven from a script in place of the keyboard, headless: both arms move
together in the commanded directions, settle within a millimetre of the
target, stop at the speed and yaw limits and at the walls, return home on
request, and the tick costs the same as following the shapes (838 µs mean,
3.6 ms max, at most 18 QP iterations, no safe-mode entries). The one gap: the
box is the same for both arms, and the corner nearest the bus (small x, y
toward the other arm) is outside the arm's reach — driven there, the right arm
stopped about 2 cm short and held, with no solver trouble.

## Simulation: sensors and disturbances

How `pat_simulation` corrupts what it publishes and disturbs the plant. The
short version, with the YAML to switch each on, is in
[`TUTORIAL.md`](TUTORIAL.md#9-make-the-simulation-harder).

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
| table drag | `chaser_damping` / `_frictionloss` in `simulation.yaml` | yes, but not per-tick |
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

## What the test suite asserts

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

## NMPC formulation: known limitations

- **The arm's real torque limit is unsettled, and the two models disagree.**
  `arm_common.yaml`'s `model_tau_max` is 0.25 N·m per joint; `air_bearing_table.xacro`'s
  `<motor ctrlrange>` is ±10 N·m (joint2/joint3) and ±5 N·m (joint5), so the
  simulated actuators deliver up to 40× what the controller will command. One of
  the two is wrong about the hardware. Everything downstream scales off whichever
  it is — the derived SQP trust region and the torque constraint both come from
  `model_tau_max`.
- **The soft-constraint penalties are expensive once the box is actually active.**
  With `joint_slack_*` at 1e3/1e4 and the arm parked outside a software limit, the
  solve runs ~8 ms and produces a handful of NaN solves (~9 in 300). The
  accompanying "55% of ticks over budget" was measured at `control_hz: 200` with
  `warm_start: 2`; both have since changed, so the over-budget share needs
  redoing against the 10 ms period. In nominal
  operation the slacks are inert (~1e-16), so this only bites off-nominal — which
  is when the deadline matters most. `peak slack` on the profile line is the
  signal to watch. That cost is buying something real — full recovery of the joint,
  see below — so the retune question is how cheaply the same recovery can be had,
  not whether to abandon it. Note the earlier measurement suggesting 100× smaller
  weights were nearly free was taken while the rollout clamp was still masking the
  constraint, so it needs redoing.
- **Constraints are only imposed on the 25 ms horizon grid, not between its
  nodes.** `Ts: 0.025` against a 10 ms control period is the ordinary
  receding-horizon arrangement — a 1 s horizon at the control rate would need
  N=100 — and re-solving faster than the grid is extra feedback, not a defect.
  `Ts` being a non-integer multiple of the period costs almost nothing in itself;
  the one place it shows is Tier 1, where a stage is then held for 3,2,3,2 ticks
  instead of uniformly, which is a few ms of irregularity inside a ≤50 ms replay.
  What *was* wrong is separate: the warm-start shift advanced `u_bar_` by a whole
  stage per tick, i.e. 25 ms of plan per 10 ms of real time, so every tick
  linearised around a trajectory 15 ms of plan ahead of the arm. It now advances
  by `control_period / Ts` with linear interpolation. Measured, paired: `it_mean`
  7.41 → 7.42, `it_max` 14 unchanged, tick time indistinguishable, mean EE error
  0.09585 → 0.09574. Correct, and worth ~0.1%. It does **not** rescue
  `warm_start: 2`, which still reaches 106 iterations with the shift corrected —
  the dual iterate is the problem, not the shift rate.
  Two consequences are worth knowing: nothing bounds the joint states between grid
  nodes (each tick re-imposes the box from the fresh measurement, which mitigates
  but does not guarantee), and the solver sizes `u_0` as if it acted for 25 ms when
  it is applied for 10, so the weights are tuned around an authority the arm does
  not quite have. A non-uniform grid — first step at the control period, coarser
  after — is the fix if either turns out to matter; neither has been measured.
- **Joint velocity limits have no model source.** MJCF has no velocity range, so
  `qd_max` comes from the per-node `limits.qd_max` (2.0 rad/s) for owned joints and
  a hardcoded 10.0 rad/s default for the rest — and the rollout clamp is
  `rollout_v_clamp_mult` × that, so non-owned joints are clamped 5× looser than
  owned ones. Position and torque limits are both single-sourced now; this one is
  not. The velocity rows also carry a milder version of the clamp problem fixed
  for positions: the clamp sits at 2× the limit, so the velocity box can only be
  masked once the rollout exceeds twice its bound.

## OMPC and SMC: known limitations

- **The SMC's switching gain is untuned.** It rails the 0.25 N·m limit on about
  6000 joint-ticks at 1× on the circle and tracks 49 mm at 3×, where the NMPC and
  OMPC do not rail on the 1× circle. `ρ` (Shi Eq. 27, a function of `|H_g⁻¹|`,
  `|Cv|`, `|v_ee|` and `tau_bound`) and the boundary layer `ε` are where to look;
  the VORTEX values were tuned for a different arm.
- **Neither law constrains anything.** The torque limit is a clamp and the joint
  limits are not seen at all, so a command that wants more than the arm can give
  saturates rather than being re-solved. Only the NMPC has joint and torque
  constraints.
- **The model includes the other arm's joints, which the node does not command.**
  `L⁻¹ = J H_g⁻¹ Jᵀ` is built over all six joints (as the NMPC's prediction model
  is) but only this arm's three torques are published, so the other arm's reaction
  through the base is modelled as if this node drove it. The offline comparison
  holds the other arm at its start pose, which hides it.
- **OMPC has no preview.** Its error prediction looks one step `Ts` ahead using the
  current reference velocity and acceleration, so a reference that turns sharply
  (the rectangle's corners) is followed late: 19.8 mm mean error against the
  NMPC's 3.73 mm.
- **The comparison is offline, exact-state and single-run.** Noise, the observer,
  flight sensing and the live stack are not part of the numbers above.

## Disturbance observer

A generalised-momentum observer (De Luca & Mattone) estimating the generalised
force the model does not account for: unmodelled link inertia, air-bearing drag,
contact reaction. It runs on its own realtime thread in the arm node when
`observer: "momentum"` is set (default `"none"`), publishes
`/chaser/arm/<side>/disturbance`, and can feed the command through
`observer.ff_gain`, which ships at 0 (see "Running it" and "Feeding it into the
command" below). The derivation is in `observers/momentum_observer.h`; what
matters here is why this one and what it measures.

It never differentiates a measured velocity — the derivative of momentum is
removed by integrating instead. That is the reason to prefer it over a linear
extended state observer here: encoder-derived velocity is the noisiest signal
available, and an LESO's disturbance channel differentiates twice, with noise
scaling as the cube of its bandwidth. The single gain `K` is per DOF and sets the
response directly, with the estimate reaching the true disturbance at time
constant `1/K` (asserted against a synthetic plant, not just claimed).

It runs on the full `nv` system and reduces the *answer* to joint space, reusing
the cached `H_bb_inv_H_bm` that already produces `Cv_joints`. The identity the
derivation rests on holds for the full mass matrix and not for the
base-eliminated `H_g`, so this avoids needing it in reduced form at all. It also
keeps the base rows, which are the net external wrench on the base — physically
meaningful on its own, and thrown away by the reduced form.

Three things measured rather than assumed:

- **The free `Ṁ` is good enough.** MuJoCo exposes no analytic `Ṁ` (its derivative
  API is finite difference throughout), so differencing consecutive mass matrices
  is ours — free, because `M` is computed every period anyway. Against a
  configuration-space finite difference (one extra `mj_fullM`, ~4 µs, able to use
  an arbitrarily small step) it is **0.3% off** at `dt = 10 ms`, `|v| = 0.64`.
  The 4 µs fallback is not needed.
- **The error floor is set by speed.** With no disturbance applied the estimate
  sits at **8×10⁻⁵** at 0.2 rad/s and **0.35** at 3.0 rad/s — the divided
  difference is first order in `dt`. 3 rad/s is far beyond what the arm does.
- **`update()` reaches the allocator zero times, including the first call.**
  Every buffer is sized in the constructor, making it stricter than the control
  tick, which still allocates its returned vector.

Two traps it is built to avoid, both covered by tests: the integrator is seeded
with the momentum on the first update, so the estimate starts at exactly zero
rather than reporting the vehicle's own momentum as a disturbance; and `τ` must be
the **applied** torque, not the planned one, since the controller clamps per joint
before publishing and the clamped difference otherwise looks like a disturbance.

### Scored against contact, deterministically

`contact_bench` drives one arm into the target and compares the estimate against
MuJoCo's own `qfrc_constraint` on the tick it was computed. One process, no ROS,
no DDS, no wall clock, no RNG — the same reason `nmpc_bench` and the constraint
ladder are offline. Two runs produce a byte-identical 800-row series, which is
what makes a sweep mean anything.

```bash
ros2 run pat_arm_control contact_bench --seconds 8 --free-target
ros2 run pat_arm_control contact_bench --free-target --sweep-gain 10,20,40,80,160
```

Base pinned, target free, setpoint 8 cm past the target's face, exact
measurements. 144 of 800 ticks in contact, `geom29/31--target_body`:

| `observer.gain` | peak recovered (3 joints) | correlation |
|---|---|---|
| 10 | 0.11 / 0.11 / 0.09 | 0.14–0.22 |
| 20 (default) | 0.20 / 0.19 / 0.17 | 0.25–0.29 |
| 40 | 0.33 / 0.32 / 0.29 | 0.37–0.38 |
| 80 | 0.61 / 0.60 / 0.56 | 0.46–0.48 |
| 160 | 1.18 / 1.16 / 1.08 | 0.42–0.44 |

The tick's torque is applied to the plant *before* `qfrc_constraint` and `qacc`
are read, so the truth and the estimate scored against it describe the same
instant under the same torque. `mj_step` on its own leaves both describing the
start of its last substep, under the previous tick's command.

Four things this establishes:

- **Contact is detected within one control tick** (10 ms) at every gain. The
  quiet-run floor on these joints is 0.008–0.014 N·m against a 0.02 N·m
  threshold, so the zero-tick latency is a detection and not the floor.
- **The recovered peak scales linearly with gain** — doubling K doubles it,
  crossing 1.0 near 160. That is a first-order low-pass acting on a transient
  shorter than its own time constant, and it is uniform across joints whose
  true peaks span 0.90 to 14.1 N·m, so it is the filter and not a modelling
  error.
- **The mean is already right at the default gain.** Over the contact window,
  truth vs estimate averaged −0.353/−0.301, 0.162/0.139, 0.0215/0.0188 — 85–87%
  — while the peak ratio was 0.20. A low-pass preserves the average and
  flattens the spike, so the observer is a good estimator of sustained
  disturbance and a poor one of impulse. That is the same conclusion the
  collision study reached from the other direction.
- **Correlation peaks near gain 80 and then falls.** Past there the estimate
  overshoots rather than tracking better.

### Scored against drag

The other half of what the observer is for, and the one the plan calls the
headline validation. Air-bearing table drag is modelled as joint damping, so the
force the scene applies is exactly `−damping × velocity` at every instant — a
disturbance whose true value is known analytically rather than read back from
the solver, and one the controller's model has no term for at all.

```bash
ros2 run pat_arm_control contact_bench --seconds 8 --drag 0.5
```

`--drag D` sets the base damping to D and parks the target out of reach, so the
only unmodelled force is the drag. Scored over the second half of the run, at
the default gain:

| base damping | fx ratio | fy ratio | tz ratio |
|---|---|---|---|
| 0.05 (shipped) | (1.21) | 1.00 | 1.00 |
| 0.5 | 0.96 | 1.02 | 1.01 |
| 5.0 | 1.00 | 0.97 | 0.95 |
| 50.0 | 1.05 | 1.06 | 1.03 |

**95–106% recovery across a 1000× span of damping**, with RMS error around 1% of
the signal. The 1.21 is on a signal of 1×10⁻⁵ N, below the estimator's own error
floor, so it is not a meaningful ratio — the shipped table drag is simply too
small to measure against.

This measurement is why the drag test needed an offline harness rather than the
live stack, and it resolves a conflict in the plan: it asks for the base pinned
throughout *and* for drag to be recovered, but drag is proportional to velocity,
so a pinned base has none to measure. A deterministic short run at moderate
damping is both — the base moves enough to produce drag without drifting far
enough to make the setpoint unreachable.

### Scored against model error, and whether the feedforward helps

The realistic ISAM case: the arm carries a payload, or its as-built links differ
from the CAD the controller was given, so the controller computes the wrong
inertia for every joint. `--mass-scale S` scales every arm link's mass and
inertia in the *scene* only, leaving the controller's model untouched.

```bash
ros2 run pat_arm_control contact_bench --osc 0.03,0.15 --seconds 24
ros2 run pat_arm_control contact_bench --mass-scale 1.2 --osc 0.03,0.15 --seconds 24 --ab-ff 1.0
```

Three things this mode needs that the others do not.

**The arm must be accelerating.** The mismatch torque is
`(M_scene − M_model) q̈`, identically zero at rest however wrong the masses are
— a static arm with 3× mass on two links estimates `0.000`. So the setpoint
sweeps a sine instead of holding a point.

**The truth cannot be `qfrc_constraint`.** Nothing is touching, so it is zero.
The truth is instead `M q̈ + bias − τ`, computed from the plant's real
acceleration and the controller's own model — which *is* `d` by definition. The
observer never touches an acceleration, so the two share no arithmetic. Over a
contact run, where both channels apply, they agree to **under 1×10⁻⁴ N·m on a
14.1 N·m signal**, which is what earns the residual channel its credibility
where `qfrc_constraint` cannot check it.

**The base must not be pinned.** The feedforward acts on the *base-eliminated*
estimate, and the Schur reduction `d_m − (H_bb⁻¹H_bm)ᵀ d_b` mixes the base rows
into every joint row. Pinning at damping 500 therefore feeds the rig's own drag
straight into the command. The oscillating modes use the table's own 0.05
instead, and the setpoint is tracked in the **base's frame** so drift cannot put
it out of reach — over 24 s the base moves 3 mm.

Estimate against the mismatch torque, scored by amplitude over the settled
window at the default gain:

| arm mass | disturbance (RMS, `joint2_L`) | recovered | correlation |
|---|---|---|---|
| 1.2× | 0.0033 | 1.00 | 1.00 |
| 1.5× | 0.0455 | 1.00 | 1.00 |
| 2.0× | 0.0793 | 1.00 | 1.00 |
| 3.0× | 0.1148 | 1.00 | 1.00 |

Scored by **amplitude**, not by signed peak: this disturbance oscillates with
the setpoint, and two signed oscillations can take their largest-magnitude
samples on opposite half-cycles, which turns a near-perfect estimate into a
large negative ratio. The peak ratio is right for a transient like contact and
wrong here.

Then the question the estimate alone cannot answer — does *acting* on it improve
anything? Three runs of one scenario, 1.2× mass, 0.03 m at 0.15 Hz:

| | mean EE error | peak | RMS |
|---|---|---|---|
| correct model, feedforward off | 0.02115 | 0.03343 | 0.02329 |
| 1.2× mass, feedforward off | 0.02329 | 0.03662 | 0.02560 |
| 1.2× mass, **feedforward on** | **0.02133** | **0.03364** | **0.02346** |

The model error costs 2.14 mm of mean tracking error; the feedforward recovers
1.96 mm of it — **92%** — landing within 0.9% of the unperturbed baseline. The
baseline row is what makes that readable: 8% off the *total* error could have
been anything, but 92% of the error the model error *caused* is the claim.

**It only works below the feedforward cap**, and the cap is tight. With
`model_tau_max: 0.25` and `ff_max_frac: 0.3`, the feedforward has 0.075 N·m of
authority per joint:

| arm mass | disturbance | vs cap | tracking improvement |
|---|---|---|---|
| 1.1× | 0.0097 | under | +1.0% |
| 1.2× | 0.0190 | under | +0.9% |
| 1.5× | 0.0455 | under | −0.4% |
| 2.0× | 0.0793 | **over** | −3.4% |
| 3.0× | 0.1148 | **over** | −3.3% |

Past the cap the feedforward makes tracking *worse*, so the report prints the
cap, the joint's torque limit and the saturation count beside every result.

The improvement is also small whenever the arm is working near its torque
limit, and that is the dominant effect at larger amplitudes — at 0.15 m and
0.25 Hz, `joint2_L` and `joint3_L` sit at the 0.25 N·m rail for 186 and 135 of
2000 ticks, and the mean tracking error is then **invariant to a 3× mass change**
(0.1178 to 0.1254 m across the whole range). There is nothing for a feedforward
to recover when the limit is the actuator rather than the model. Hence the
measurement is taken at an amplitude the arm can actually follow, and the report
prints peak commanded torque and ticks at the rail so a torque-starved run is
never mistaken for a tuning result.

A joint-range contamination guard comes with it: nothing can touch in this mode,
so a nonzero `qfrc_constraint` is the arm against its own stop — impulsive, in
the same vector, and large enough to dominate the smooth mismatch torque. At
0.25 m amplitude it produced a 0.447 N·m spike against a 0.095 N·m median. The
report counts those ticks and says so.

### What the gain costs, and why the default is right

The contact sweep above only says what a gain *buys*, because `contact_bench`
reads the plant exactly. What it costs is measured separately, in
`MomentumObserver.NoiseAndSignalBothScaleWithGainSoSnrIsNotFree`: the residual
is `K(Mv − I)`, so an error in the measured velocity reaches the estimate
multiplied by `K·M`. With σ = 0.01 rad/s on velocity:

| `observer.gain` | estimate noise σ | steady recovery of a constant 1.0 |
|---|---|---|
| 10 | 0.25 | 1.03 |
| 20 (default) | 0.52 | 1.06 |
| 40 | 1.11 | 1.09 |
| 80 | 2.60 | 1.11 |
| 160 | **9.49** | 1.11 |

Noise grows *faster* than linearly — 37× across a 16× gain span — while the
sustained signal **saturates by gain 10**. Gain 160 therefore buys 8% more
sustained accuracy for 37× the noise.

Putting the two tables together settles the tuning:

- **For drag and model error, low gain.** The signal saturates almost
  immediately, so anything above ~20 is pure noise cost. The contact sweep's
  "higher recovers more peak" does **not** generalise.
- **For contact, raising the gain is still not worth it**, despite the peak
  recovery being linear in K — because *detection already happens within one
  control tick at every gain tested*. Peak magnitude is not what detection
  needs, and it is the only thing the gain improves.
- **So the shipped `observer.gain: 20.0` is the right default**, and the figure
  that matters for using it is the noise: ±0.52 N·m on a signal of order 1.
  That is why `observer.ff_slew` and `ff_max_frac` are not optional dressing —
  feeding an estimate that noisy forward at full authority would inject serious
  torque noise.

**And this is why `ff_gain` ships at 0, despite the feedforward recovering 92%
of the tracking error that model error causes.** That measurement is taken on
*exact* measurements, so it is an upper bound. At σ = 0.01 rad/s the estimate
noise is 0.52 N·m, against a feedforward cap of 0.075 N·m — **7× the entire
authority the feedforward has**. The command would saturate on noise alone, in
both directions, every tick. Turning `ff_gain` up is therefore a decision that
waits on a measured encoder spec and the Phase 2.1 sensor model, not on the
observer, which is already accurate enough.

The σ = 0.01 rad/s is an assumption, not a measured encoder spec. The shape of
the trade-off does not depend on it (both columns scale with σ), but the
absolute noise figure does.

Two scenario facts worth knowing before changing it:

- **Pinning the target ruins the measurement.** A pinned 20 kg body is a rigid
  wall, so the arm impacts and bounces: contact drops to 12 of 600 ticks, true
  peaks jump to 107–221 N·m and `max|Mdot|` to 74 against 0.78. `--free-target`
  is what produces a sustained push, and it is what the original collision
  study used.
- **`ee_targets.yaml`'s waypoint loop does not reach the target.** Its offsets
  are *relative* (+0.20/+0.25 m) and only command the EE out to x ≈ 0.127,
  short of the target's face at 0.18. Contact needs a setpoint driven past the
  face, which is what `--setpoint` defaults to.

### The same measurement against the live stack, and why it was abandoned

With the base pinned, the target at `initial_target_qpos: [-0.0175, -0.42, 0.0]`
and a **sustained setpoint 8 cm past the target's face** (x = 0.26, y = −0.42 —
a shove, not `ee_targets.yaml`'s waypoint loop, which only commands the EE out
to x ≈ 0.127 and never reaches the target), the arm contacts the target and
`tools/observer_score/score_observer.py` scores the estimate against
`qfrc_constraint`:

- **Contact is detected every run**, with the correct sign on all three joints
  and a consistently positive correlation (+0.37 to +0.73).
- **The estimate under-reads the peak**, ratio < 1 in 8 of 9 joint-runs —
  consistent with a first-order low-pass of a transient.

**Do not read a magnitude off these runs.** The live scenario is not repeatable
enough for it: two runs of an *identical* configuration gave peak-force ratios
of 0.37/0.41/0.42 and 0.52/0.24/0.29, because the impact's peak depends on the
arm's state when the setpoint arrives and node startup timing shifts that by
tens of milliseconds. The true peak itself varied by 50% between those runs. A
gain sweep across such runs measures the startup jitter, not the gain — and a
tuning conclusion drawn from it would be noise. The magnitudes above come from
`contact_bench` instead, for exactly this reason.

Running the live scenario is still worth doing, as an end-to-end check that the
observer thread, the mailboxes and the topic all work in the real stack. It is
just not where a number comes from.

Two instruments exist for it, both on the sim's `publish_ground_truth` path:
`ncon` alongside `qfrc_constraint`, because that vector carries contact AND
joint-limit forces and the two are indistinguishable without it (an
uncontrolled limp arm drifting into its range limit produces a convincing false
contact signature); and a throttled contact-pair log naming the geoms, because
the loaded DOFs alone cannot tell an arm-vs-target contact from the two arms
touching each other.

A caution carried over from the collision experiment: **contact was never what
destabilised the NMPC.** Driven into the target with the base pinned, the
controller was indistinguishable from baseline (TIER 0, 0.00% over deadline);
what destabilised it was base drift making the world-frame setpoint unreachable.
The value here is model error and contact *detection*, not impulse rejection —
no observer compensates an impulse.

### Running it

`observer: "momentum"` in `arm_common.yaml` starts it on its own thread, at
`observer.hz`, pinned by `rt_cpus_observer`. It publishes
`/chaser/arm/<side>/disturbance` — this arm's joint rows plus `base_fx`,
`base_fy`, `base_tz` — and **nothing consumes it**, so switching it on does not
change the torque command at all. That is what makes it safe to leave enabled
while being tuned.

Give it different cores from the control thread; sharing one is most of what
having its own thread was for. With `rt_priority: 80` / `rt_priority_observer:
75` and separate `rt_cpus`, `ps -L -o tid,cls,rtprio,psr` shows the two as
`FF 80` on one core and `FF 75` on another, with the DDS and executor threads
still `TS`. Control above observer, so a tick preempts an observer step.

It is a separate thread rather than part of the tick — which would have been
cheaper, since the tick already computes a mass matrix at rollout node 0 —
because the two fail differently. The controller can miss a period and recover
on the next one; the observer integrates, so a period it skips is a permanent
offset in its integral. Its own thread lets it hold cadence through a tick the
solver is struggling with. `no_state` in its 1 Hz report is therefore a
correctness signal, not just a dropped sample.

It shares one `FloatingBaseDynamics` with the control thread rather than loading
a second model: `mjModel` is read-only once loaded, and what must not be shared
is the `mjData`. `fullDynamics(q, v, ws, …)` takes a per-thread `Workspace` for
exactly that, which is a distinct type precisely so the requirement cannot be
overlooked — `dynamicsAt()` and `integrateStep()` use mutable members the
rollout reuses, so they are *not* safe to call from a second thread.

**`observer.hz` must not exceed the rate `/chaser/odom` and
`/chaser/arm/joint_states` arrive at** (100 Hz as shipped). The estimator
differences consecutive mass matrices, so stepping faster than the data changes
makes `Ṁ` zero on the steps in between and the `Cᵀq̇` term wrong — more steps,
worse estimate.

### Feeding it into the command

`observer.ff_gain` is how much of the estimate the controller actually cancels,
and it is **0 by default even with `observer: "momentum"`** — the observer runs,
publishes and can be scored without touching the torque command. Compensating an
estimate closes a loop around it, and the estimate has its own lag and its own
error floor, so full authority is the last step rather than the first. Bring it
up in stages: measure, then 0.5, then 1.0.

Three guards sit between the estimate and the actuators, each with its own test
because each catches a different failure:

| guard | what it catches |
|---|---|
| `observer.ff_max_frac` | a wrong *steady* estimate — the residual is unbounded by construction, since during hard contact it is whatever the contact was |
| `observer.ff_slew` | a wrong *fast* one — contact makes the residual step within a tick or two, and handing that to a motor is a torque discontinuity |
| safe-mode entry | a bad state producing a bad estimate while the tier system is already handling a failure |

The safe-mode reset matters for *recovery* rather than for safe mode itself:
`dampingTorque` never consults the feedforward, so what the reset prevents is the
first tracking tick afterwards applying the stale pre-failure value as a step.

**The QP's torque bounds shift by the same amount the command does**, so a torque
limit keeps meaning what it says. Without that the solver would plan against a
budget the command does not have, and the per-joint clamp would quietly take back
what it had planned. The bounds move, they do not widen — the arm keeps exactly
the authority it had.

One consequence worth knowing when designing a test against it: **a mass error is
invisible while the arm is still.** Inertia only produces a force error under
acceleration, so 3× mass on two arm links with the arm holding a pose gives an
estimate of 0.000, correctly. Any model-error measurement has to have the arm
moving.

Feeding `d̂` into the rollout's `integrateStep`, so the *plan* anticipates the
disturbance rather than only the command correcting for it, is deliberately not
done. It is more faithful and materially riskier, and it is a separate decision
once the command feedforward above has been measured.

### Measured against an injected wrench

`pat_simulation`'s `disturbance.chaser` applies a known world-frame force, so
the estimate can be scored rather than eyeballed. A 1.0 N step on the free base,
observer at 100 Hz, gain 20:

| when | estimated `base_fx` |
|---|---|
| peak | **0.9996 N** |
| first ~2 s after the step | 0.998–0.996 N |
| later, base at ~0.2 m/s | 0.87 → 0.67 N |

So **0.1% of the injected force in the regime that matters**, decaying as the
undriven base runs away. Sweeping the magnitude shows the same thing from the
other side — 0.25 N recovers to 99%, 0.5 N to 88%, 1.0 N to 72% when sampled at
a fixed late time, because a larger force means a faster base by then, not
because the estimator scales wrongly. It is the velocity-dependent `Ṁ`
divided-difference error, the same one the unit tests bound, and the runaway
base is already the documented confound for every free-base run past ~15 s.
The other five rows stayed near zero throughout, so it attributed the force to
the right DOF.

## Base state estimator (`nav_node`)

Flight has no mocap. The chaser has an IMU, a star tracker for attitude, and a
relative-navigation sensor for position — the last two slow and late. `nav_node`
fuses them into `/chaser/nav/odom` (pose, twist and covariance), which the arm
NMPC reads instead of `/chaser/odom` when launched with `with_nav:=true`.

```bash
# flight sensing, end to end
ros2 launch launch/full_stack_nmpc.launch.py with_targets:=true with_nav:=true \
  sensor_profile:=$(ros2 pkg prefix pat_simulation)/share/pat_simulation/config/sensors_flight.yaml \
  nav_params:=$(ros2 pkg prefix pat_gnc)/share/pat_gnc/config/nav_flight.yaml
```

The filter is `ImuEkf` (`pat_gnc/navigation/imu_ekf.hpp`, with the papers each
part follows cited in its comments). The IMU drives it, so it needs no model of
what moves the base — arm reaction and contact show up in the accelerometer
directly. It estimates the gyro and accelerometer biases. It places a late
measurement at the time it was taken by replaying the stored history, which
gives exactly the result an on-time measurement would have (to rounding,
`ALateMeasurementGivesExactlyTheOnTimeResult`). It also rejects outliers
with an innovation gate, and never allocates after construction.

`nav_node` runs it on its own `SCHED_FIFO` thread (`rt_priority_nav`,
`rt_cpus_nav`), with the same lock-free hand-off as the arm controller, now
shared in `pat_rt`. At startup it times a worst-case replay on the machine it
is on and refuses to start if one odometry message's worth cannot fit half a
wake: on the dev box, 232 µs for 256 steps against a 1 ms budget at 500 Hz.

### Scored against MuJoCo, deterministically

`nav_bench` (in `pat_simulation`) runs the scene as the plant, corrupts its
sensors through the simulator's own `SensorModel`, feeds `nav_node`'s own
navigator, and compares against truth — including the biases actually applied,
which only the simulator knows. One process, fixed seeds, byte-identical output.

```bash
ros2 run pat_simulation nav_bench              # one 60 s run, flight profile
ros2 run pat_simulation nav_bench --seeds 20   # Monte-Carlo consistency
```

The flight profile (`sensors_flight.yaml`, mirrored in `nav_flight.yaml`) is
taken from datasheets: a STIM300-class MEMS IMU, a smallsat star tracker at
0.1 mrad and 5 Hz, 0.1 s late, and an AVGS-type cooperative video guidance
sensor (NASA MSFC, flown on Orbital Express) for the relative-nav fix: 5 Hz,
0.15 s late, 4 mm along the line of sight to the client (world x, with a 1 mm
range bias) and 0.2 mm across it, its first range band at the scene's ~0.9 m.
Only the sensor's output is modelled; its range window and field of view are
not, and the scene's 0.9 m is inside the real sensor's 1 m minimum range (see
the YAML comment). One seed:

| state | error rms | filter's own σ |
|---|---|---|
| position | 2.2 / 0.8 mm | 2.2 mm |
| yaw | 0.055 mrad | 0.050 mrad |
| velocity | 1.6 / 1.1 mm/s | 1.7 mm/s |
| gyro bias | 0.020 mrad/s | 0.018 mrad/s |
| accelerometer bias | 0.29 / 0.36 mm/s² | 0.41 mm/s² |

**The covariance is honest.** Over 20 seeds the seed-averaged NEES sits inside
its 95% χ² band on 94.3% of instants (about 95% is what a consistent filter
gives), mean 7.52 against 8. That matters because the covariance is published:
it is what anything downstream uses to decide how far to trust the estimate.
The yaw innovations average 0.97 against 1; the position innovations average
1.03 against 2 because the filter takes one isotropic σ, 4 mm, which is right
along the line of sight and about 20x too large across it, so the across axis
adds almost nothing. That is the filter being cautious, not overconfident.

**The sensors set the accuracy, not the tuning.** Told the truth, the filter is
already the best these sensors allow. Over 10 seeds, moving any one of its noise
settings ×0.5 or ×2 leaves the error the same or worse (up to +15%). Telling it
the position fix is twice as good as it is makes it reject the real fixes and
diverge. 2-D position rms, 10 seeds:

| relative-nav fix | position | yaw |
|---|---|---|
| generic lidar/vision, 15 mm, 2 Hz, 0.5 s late (the previous profile) | 13.7 mm | 51 µrad |
| AVGS-type, 4 / 0.2 mm, 5 Hz, 0.15 s late (as configured) | 2.5 mm | 51 µrad |

The relative-nav fix limits position. On the previous profile a fibre-optic
gyro IMU (LN-200S) improved position only from 13.7 to 12.0 mm.

**Without a position fix** (`--no-position`, `imu_ekf.use_position: false`)
position drifts 24 m in a minute, but the filter's own σ grows to 26 m, so it
says so, and the accelerometer bias stays at its prior: it cannot be told apart
from real acceleration. Flight needs the relative-nav sensor; until Phase 3
vision exists, arm work keeps a mocap-grade `/chaser/odom`.

**Sensor latency has to be right to well under a millisecond.** While the base
turns, a timing error is a yaw error, and the star tracker is accurate enough to
notice. `--latency-scale` mis-states every latency by the same factor, so a
star-tracker error of ±1 ms comes with ±1.5 ms on the position fix, which on
its own barely matters (position 2.2-2.7 mm across the whole table):

| star-tracker latency error | yaw error | NEES (8 is honest) | star-tracker fixes rejected |
|---|---|---|---|
| 0 | 0.055 mrad | 6.5 | 1 of 299 |
| ±1 ms | 0.21–1.0 mrad | 22–85 | 17–143 |
| ±5 ms | 0.9–1.5 mrad | 111–159 | 175–216 |
| ±10 ms | 10.4–18.9 mrad | 185–233 | 273–288 |

So on hardware the drivers must stamp each reading with its acquisition time
and the configured latency should be zero; a fixed latency guessed to the
nearest few milliseconds is not good enough. The same effect is why a late
measurement goes to the *nearest* history step, not the one at or before it:
`stamp - latency` routinely lands a rounding error below the right step, and
one step early cost NEES 11 against 8.

**A sensor slower than its message is fused once per reading.** The 2 Hz
position fix and 5 Hz star tracker ride on 100 Hz odometry, so each reading
arrives many times; `imu_ekf.skip_repeated` (on by default) fuses it once.
Fusing every copy as new would make the filter wildly overconfident.

### What it costs the arms, live

`tools/nav_score/score_tracking.py` recovers the arms' TRUE end-effector
position from the simulator's ground truth. The arms' own `ee_pose` is in the
frame they believe the base is in, which hides the estimate's error. Three
45 s runs each, waypoint loop, headless, measured with the EARLIER flight
profile (5 mm position fix 0.2 s late, 0.5 mrad star tracker); the offline,
deterministic version on the current profile is `tools/thesis_eval`'s
`observer` study:

| | left arm true error | right arm true error | EE error from the estimate |
|---|---|---|---|
| perfect `/chaser/odom` | 29.4–29.6 mm | 25.6–25.8 mm | 0 |
| flight sensing, `/chaser/nav/odom` | 29.9–30.2 mm | 28.3–28.5 mm | 4.4 mm mean, 11 mm worst |

The means are dominated by the transient after each waypoint step; the
estimate adds ~0.5 mm (+2%) on the left arm and ~2.7 mm (+10%) on the right, and
the repeats agree to a few tenths of a millimetre, so that difference is real.

Arm timing over 120 s, `run_trial.sh -g -a visualise:=false`, without and with
the estimator, flight profile and the arms on the estimate:

| | tick mean | max | p95 | over deadline | retries |
|---|---|---|---|---|---|
| perfect, no `nav_node` | 849 µs | 4.3 ms | 2.46 ms | 0.00% | 0 |
| flight + `nav_node` | 905 µs | 4.9 ms | 2.53 ms | 0.00% | 0 |

+56 µs mean for everything added at once: the nav thread, a forward pass every
physics step for the 500 Hz IMU, and `/clock` at 500 Hz into every node.
`nav_node` itself averaged 11 µs a wake, 206 µs worst, no overruns.

## Settled by measurement — don't redo these

- **Hard `lb == ub` bounds are deliberately NOT declared as equalities.** The
  stage-0 state pin and the terminal velocity constraint reach HPIPM as coincident
  inequality bounds rather than through its equality path (`nbxe` / `idxbxe`). The
  equality path was implemented and measured, and lost on every count:
  enforcement is identical either way (`lb == ub` pins the row on its own), the
  solution moves only at ~1e-8, and under `PARTIAL_CONDENSING_HPIPM` the solve is
  consistently about **2× slower** (~70 µs vs ~35 µs on the double-integrator case
  in `test/`). The `idxbxe` index convention is also undocumented in the installed
  HPIPM headers and cannot be distinguished by any observable behaviour, since a
  mis-declared row is not unpinned — it silently mis-declares a different row
  instead. Revisit only with HPIPM sources to hand.
- **`qp.warm_start: 2` (primal+dual) earns its place.** Over a 400-tick closed
  loop: 443 µs/solve at `2`, against 1176 µs cold and 1221 µs primal-only, with
  identical tracking and torque in all three. The dual warm start is doing the
  work, not the primal one.
- **The rollout clamps joint position to the MECHANICAL range, never to the
  software margin.** This looks like an arbitrary choice and is not. The joint box
  is written on `Δq = q − q0`, so clamping the rollout into the configured margin
  puts the nominal trajectory inside the box by construction, and the
  multiple-shooting defect `b_k` then hands the QP that teleport as achievable
  dynamics. Measured with the clamp on the software margin: the QP planned
  `Δq₁ = 0.70` where bounded torque reaches ~0.017 in one step, soft slack read
  ~1e-13 with the arm 0.7 rad outside its limit, and hard constraints never
  failed. Clamping to the mechanical range keeps the singularity protection the
  clamp exists for — that range *is* the reachable configuration space — while
  leaving the margin for the QP to enforce.
- **Constraint configuration: a SOFT box with HARD torque rows.** The box is soft
  because its slack is the only mechanism that recovers a joint; the torque rows
  are hard because soft ones buy nothing on x86-64 and collapse on aarch64. With a
  joint parked 0.70 rad outside its software limit for 300 ticks, on current
  tuning:

  | config | recovers | time outside (rad·s) | availability | worst outage | tick mean | over | NaN |
  |---|---|---|---|---|---|---|---|
  | soft box, **hard torque** | **0.699 → 0.000** | **0.353** | 96.7% | 10 ticks | **2123** | **5.3%** | **5** |
  | soft box, soft torque | 0.699 → 0.000 | 0.372 | 96.7% | 10 ticks | 5686 | 39.7% | 60 |
  | hard box + guard | 0.699 → 0.547 | 0.91 | 100% | 0 | — | — | 0 |
  | hard box, no guard | 0.699 → 0.593 | 0.96 | 0% | 300 ticks | — | — | 300 |

  The soft box's slack **is** the restoring mechanism: it brings the joint all the
  way back. Hard + guard looks best on availability and speed but recovers only
  22% of the excursion and spends 2.8× as long outside, because the guard relaxes
  on 100% of ticks and the box stops constraining anything. Raw hard is a total
  outage — the historical "fails every loop", reproduced.

  **Hard torque rows are better or equal on every column**, which inverts what this
  section used to say. Same availability, same worst outage and the same full
  recovery, plus less time outside the limit, a 2.7× faster mean tick in this
  scenario, 7.5× fewer deadline overruns and 12× fewer NaN solves. Nominal and
  aggressive-setpoint runs are indistinguishable between the two, and the live
  stack is slightly faster with hard rows (mean 859/841 µs against 966/948, QP
  iterations 7.58 against 8.17 — fewer soft rows is a smaller QP). Hardening
  changes only the QP's *plan*; the applied torque is clamped per joint before
  publishing either way.

  **The decisive evidence came from a different architecture.** Soft general rows
  are HPIPM's fragile group near infeasibility, and how fragile depends on the BLAS
  kernels underneath. Same commit, same scenario, soft box + soft torque:

  | | availability | recovery | QP status |
  |---|---|---|---|
  | x86-64 (`X64_AUTOMATIC`) | 96.7% | 0.699 → **0.000** | `0:231 2:9 3:60` |
  | aarch64 (`ARMV8A_ARM_CORTEX_A57`) | **21.7%** | 0.699 → **0.075** | `0:60 3:240` |

  Four fifths of solves returned NaN on aarch64 and the joint never came back.
  Hardening the torque rows gives 96.7% and full recovery on aarch64, matching
  x86-64 exactly; with `terminal_velocity_constraint` off the two agree to the
  printed digit on every column, so the model and the QP are portable and only
  this configuration was not. Regularisation does **not** rescue soft/soft: a
  `reg_prim` × torque-slack sweep on aarch64 peaked at 58% and was non-monotonic in
  both axes, which is scatter rather than a tunable optimum
  (`DISABLED_RegularisationStudy.SoftSoftNearInfeasibility`, and run it on the
  failing architecture — x86 passes every row, so it cannot rank them).

  Inside the margin all variants are indistinguishable in tracking
  (`ee_err` 0.0355). `DISABLED_ConstraintStudy.Ladder` regenerates the table.

  **Worth knowing how this was missed.** The previous conclusion — "hard torque is
  worse, not better", 55% availability and a 68-tick outage — was measured at
  `N: 40`, before the `nx` reduction from 19 to 13, the Cholesky `H_g` inverse and
  the warm-start retune. All of those changed the QP's conditioning, and none of
  them prompted a re-run of the study that produced the default, even though the
  study still existed and still took seconds. A measured decision outlived its
  measurement, and it took a second architecture to expose it.
- **A dedicated restoring cost term is not needed.** A box forbids being outside a
  limit and a cost term with an inward gradient looked like the missing piece, but
  the soft box already supplies one: `buildJointBoxBounds` sets
  `lbx = q_min − q0`, an absolute persistent target rather than a per-tick relative
  one, and the table above shows it recovering completely. Note also that the owned
  arm has **no redundancy** — three owned joints against a three-dimensional task,
  so the owned `J_task` block is 3×3 and invertible — meaning any joint recovery is
  necessarily paid for in EE error, roughly 0.2 m per 0.7 rad. That cost is visible
  in the table as soft's `ee_err` of 0.170 against hard+guard's 0.036.
- **Stage 0's soft-constraint mapping indexes from `nx`, not 0.** Stage 0's `nbx`
  is the full state (the measurement pin), so its general/torque rows begin at
  `nx`; every other stage's begin at `nbx_k`. Starting from 0 there softens the
  first `ng` rows of the pin itself — the task error and its rate — with the
  *torque* penalties, and leaves the stage-0 torque rows hard, the exact opposite
  of what the dims declare. It was latent (nominal slack is ~1e-16 either way) and
  invisible, because nothing reads stage-0 slack.

