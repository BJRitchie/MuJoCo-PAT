# Realtime and Jetson deployment

What it takes to run the arm controllers on time, measured on the dev box, a DGX
(GB10, aarch64) and a Jetson Orin Nano. Most of this file is the engineering
record that led to the current defaults; read the status first.

**Status at hand-over (Dec 2026).**

- On the dev box and the DGX, every law fits the 10 ms period with at least 6×
  headroom (tuned SQP-NMPC: 717 µs mean, 1.1 ms worst; see
  [`tools/thesis_eval/README.md`](../tools/thesis_eval/README.md), "Timing").
- On the **Orin Nano**, the same binary gives bit-identical control outputs to
  the DGX (132/132 cells), and runs about 4.4× slower. With the thesis' QP setting
  (cap 20, warm start plus a cold retry) both NMPCs **overrun** on 1.5–2.2% of
  ticks (worst 17.6 ms). The forced worst case (every QP fails) needs 18 ms.
- With a **cold start, no retry, and caps of 17 (SQP) / 18 (LMPC)**, the Orin
  Nano has **no overruns** (worst 7.4 ms, forced worst case 7.8 ms), with the
  same tracking (RMSE ×0.95–1.00). This setting is not the committed default
  yet; see [`HANDOVER.md`](HANDOVER.md).
- The Orin Nano image was built without `-mcpu=cortex-a78` (`build None` in
  `data/thesis_eval/machines/compare_*.txt`), so there is probably free speed
  left on the table.

The raw comparisons are in `data/thesis_eval/machines/compare_*.txt`, the tables
in `docs/assets/thesis/tables/tab_jetson_*.tex`, and the procedure in
[`tools/jetson_bench/QUICKSTART.md`](../tools/jetson_bench/QUICKSTART.md).

## Realtime readiness (Jetson)

**[`tools/nmpc_timing/README.md`](../tools/nmpc_timing/README.md) is how to run these measurements yourself** — a
trial runner, a log summariser, how to read the report line, and the ways a trial
gets silently invalidated.

**Where this stands.** The loop is hardened and instrumented: allocation-free on
the hot path bar `computeControl`'s returned vector, no mutex anywhere in the node,
the control loop on its own thread woken against an absolute deadline, `SCHED_FIFO`
/ `mlockall` / core pinning available and off by default, and `nmpc_bench` for
measuring a new machine without ROS. What the measurements say, repeatedly, is that
**this loop is compute-bound and its tail is set by clocks and power, not by
scheduling** — `cpu ~= wall` through every spike, and the governor, a battery cap
and an underpowered charger each cost more than any scheduling change.
`SCHED_FIFO`'s one demonstrated benefit is under contention, where it halves p95.

Three gates remain, and only the middle one needs hardware:

| gate | needs | status |
|---|---|---|
| aarch64 builds and computes correctly | any arm64 box | **CLEARED** — 71/71 on a GB10 (Cortex-X925/A725), natively |
| the Orin is fast enough per QP iteration | an Orin + MAXN/`jetson_clocks` | **measured on an Orin Nano** (status above): fits with a cold start and caps 17/18, not with the thesis' warm start and cap 20 |
| a realtime kernel is necessary at all | evidence of preemption or wakeup latency | **no evidence yet**; revisit only if step 4 leaves a scheduling-shaped tail |

Clearing the first gate was not a formality: it found a real defect. The soft/soft
constraint configuration collapsed on aarch64 where x86-64 passed, which is what
led to hard torque rows becoming the default (see "Constraint configuration" in
[`DESIGN_NOTES.md`](DESIGN_NOTES.md#settled-by-measurement--dont-redo-these)).
Everything else — the model fidelity tests against MuJoCo's own dynamics, the
lock-free mailbox and ring, the allocation bounds — passed on the first try.

Each node logs a timing report once a second (`reportDiagnostics`), covering
period jitter, callback wall *and* thread-CPU time, deadline misses, per-phase
durations with maxima and a histogram, QP iterations and HPIPM's own solve time.
Everything is per report window, not cumulative, so a spike does not get averaged
away. Measured on the dev box over 290 s runs of `full_stack_nmpc
with_targets:=true` at `N: 40`, both arms. The current defaults are the last row:

| `warm_start` | `control_hz` | tick mean | tick max | p95 | over deadline | `qp_iter` max | retries | periods skipped | worst miss run |
|---|---|---|---|---|---|---|---|---|---|
| 2 primal+dual | 200 | 2.4 ms | **141 ms** | 79 ms | 4.57% | **125** | 223 | 3758 | 47 |
| 0 cold | 200 | 3.5 ms | 23 ms | 13 ms | 12.99% | 26 | 0 | 328 | 97 |
| 1 primal only | 200 | 3.1 ms | 34 ms | 10 ms | 4.12% | 53 | 0 | 51 | 10 |
| **1 primal only** | **100** | 3.2 ms | **23 ms** | **10 ms** | **0.06%** | 48 | 0 | **1** | **5** |

Tracking error is identical across all four, so both settings are free on control
quality. `WarmStart.*` and `DISABLED_WarmStartStudy.Ladder` reproduce the
comparison on a deterministic closed loop.

- **Carrying the dual iterate across a setpoint step is the common worst case.**
  It makes the warm start a bad guess, HPIPM runs to `qp_max_iter` at ~0.9 ms per
  iteration, and the cold-start retry then solves the same QP again — 141 ms
  against a 5 ms period, 1–2x per setpoint change. Primal-only warm starting makes
  that **rare rather than routine**: 223 retries per 290 s becomes 0–1.
- **A failed solve no longer abandons the task.** The response is now graded
  (`safe_mode.*`): Tier 1 replays the last accepted plan, time-shifted; Tier 2 is
  the joint damping that already existed; Tier 3 latches damping so a solver that
  never recovers cannot flap between damping and tracking. Tier 1 exists because
  the solver computes N stages and applies only the first, so one bad solve leaves
  39 usable controls on the table — and on a free-floating base replaying the plan
  beats holding a torque, which keeps pushing the shared bus with nothing scheduled
  to undo it. Only the stale task *wrench* is reused; the Jacobian and the `Cv`
  feedforward are re-derived at the current measurement.

  Measured with `qp.max_iter` deliberately crippled to 14 (nominal needs ~8, hard
  ticks ~26) to provoke failures, per arm over 50 s: **104 Tier 1 entries, 209
  replay ticks, 35 damped ticks, 0 latches**, and the typical episode is a single
  replay tick. The previous policy entered damping on every failure and held it for
  `recovery_ticks`, so the same 104 episodes would have cost **at least 1040**
  damped ticks. Tier 1 recovers with no hysteresis — one good solve ends it —
  because replay was still tracking, so the handover is between two task-space
  commands rather than up from damping.
- **It does not make it impossible, and the tail reaches total solver failure.**
  The `qp_iter` maxima above (48, 53) are single samples; further runs of the same
  waypoint loop at the default settings have reached 85, and one reached **200 —
  both the warm solve and its cold retry burning the whole 100-iteration cap**,
  for a 93 ms tick, HPIPM status 2 (minimum step), and the only safe-mode entry
  observed in any run (11 ticks damped, then clean recovery). Roughly one event
  per 500 report windows, so a single run can easily miss it. Consequences:
  `qp_max_iter` cannot be tightened into a worst-case bound while the solver still
  reaches it, and the cold retry is not a reliable rescue. The tiered response above
  is what now covers it: that event would be absorbed by Tier 1 rather than costing
  11 damped ticks. What remains unbounded is the 93 ms itself -- the tiers make a
  failure cheap, they do not make the solve finish on time.
- **It is compute, not scheduling.** Thread CPU time tracks wall time to within
  0.1% even through the spikes, and HPIPM's own reported time accounts for all but
  ~60 us of the solve. A realtime kernel cannot help here; a bounded solver can.
- **Nominal is comfortable; the tail is not.** 2 iterations and ~0.85 ms of QP in
  a 3.2 ms tick, 20–40 us of period jitter. The remaining 23 ms outlier is the
  only thing between this and a 10 ms deadline guarantee.
- **The control loop allocates once per tick**, down from 1369 at the same
  `N: 30` tuning, and that one is `computeControl`'s returned vector — the
  signature returns by value, so the caller's result is necessarily a heap
  allocation. Nothing else on the tick allocates. Heap traffic on the control path
  is the classic unbounded-latency source under `PREEMPT_RT` — glibc's arena lock,
  and the page faults behind a fresh mapping — so it was removed whether or not it
  showed in a tail here. `RealtimeProfile.ControlTickAllocationCountIsBounded`
  bounds the average, `SteadyStateTicksDoNotKeepAllocating` asserts the first tick
  is where sizing happens (327, then 1 steady), and the two
  `DISABLED_AllocStudy` tests attribute whatever appears.

  | | allocations/tick |
  |---|---|
  | baseline at `N: 30` | 1369 |
  | per-node temporaries held (`NodeScratch`), `dynamicsAt` out-parameter | 843 |
  | `computeInertiaProducts` workspace + caller-owned Cholesky | 753 |
  | `evalTaskSpace` out-parameter | 629 |
  | `buildAugmentedModel` writes blocks directly | 569 |
  | per-stage QP containers held across ticks | 351 |
  | the rollout's remaining per-node destinations | 80 |
  | per-tick cost/bounds, and the solver's constant blocks | 66 |
  | torque-limit mirror, in-place defect, out-parameter returns | **1** |

  Every primitive — `dynamicsAt`, `evalTaskSpace`, `computeInertiaProducts`,
  `buildAugmentedModel`, `integrateStep`, `buildJointBoxBounds`,
  `buildTorqueGeneralConstraint`, `finalizeJointTorques` — is at **zero**, and so
  are acados, HPIPM, BLASFEO and MuJoCo: not one of the allocations was ever
  theirs. Going from 66 to 1 was two sites at exactly N each (a torque-limit
  vector rebuilt per node from values fixed at construction, and the
  multiple-shooting defect, where Eigen evaluates a matrix-vector product nested
  in a larger expression into a temporary) plus four once-per-tick locals.

  Verified numerically identical at every step (`ee_err` 0.09486, `it_mean` 7.30,
  `it_max` 15, availability 1.000 throughout). Through the 66 state it was also
  **−106 us a tick, 8 of 8 paired runs** — removing allocator traffic was a speed
  win as well as an RT one; the last 65 were not separately A/B'd.

  Four things worth knowing from doing it. Hoisting into members is **not**
  automatically faster — the compiler loses some aliasing freedom — so each step
  needs its own paired measurement. Sharing `H_bb^-1 H_bm` between `getDynamics`
  and `gjm6` (they each solved it) read as a regression over four paired runs and a
  ~8% win over the next six, so four samples settles nothing on this box. An
  allocation study has to call the code the way production calls it: measuring the
  by-value overloads after production moved to out-parameters made the study
  over-report until its residual went negative, which is what exposed it. And a
  count is not an attribution — "the rest is inside acados" was asserted from the
  fact that the remainder sat outside the measured primitives, and it was wrong.
  `DISABLED_AllocStudy.Attribution` settles it instead by resolving each
  allocation's call site with `dladdr`, grouping by originating shared object, and
  printing offsets that `addr2line` turns into file and line.
- **The QP solve is the tick**, and the first thing that actually moved it was
  shrinking the state rather than speeding up the arithmetic. `nx` was
  `7 + 2*n_model_joints` = 19, carrying Δq/qdot rows for every joint in the model;
  the six belonging to the *other* arm appeared in neither the cost (`Q` is zero on
  all joint rows) nor the constraints (the box covers `ownedJointInds` only) and no
  other row's dynamics read them, so they were free variables carried at full
  Riccati cost. `nx` is now `7 + 2*n_owned` = 13. Measured, paired and interleaved:
  **solve −26%, tick −16 to −20%**, with `ee_err`, `it_mean` and `it_max` all
  identical — the reduction is exact, not an approximation. The other arm's motion
  is still predicted, by the nonlinear rollout, which uses the whole model.
  - Worth noting the gain is far short of the `(13/19)^3 = 0.32` that pure
    Riccati scaling predicts. The realised ratio is ~0.74, i.e. an effective
    `nx^0.8`. That is NOT fixed overhead -- bucketing a 24k-tick trace by iteration
    count shows almost no per-solve constant, the cost is essentially all
    per-iteration. It is that the per-iteration work itself scales far more weakly
    than `nx^3`, because at these dimensions BLASFEO's kernels are latency-bound
    rather than flop-bound. Same conclusion the `HPIPM_TARGET` null result pointed
    at, and it caps what further size or target tuning can return.

### What a solve actually costs

From one 24k-tick trace, bucketed by iteration count (`hpipm_us` tracks `qpsolve`
to within ~35 us throughout, so this is all inside `ocp_qp_solve`):

| `qp_iters` | solve | per iteration | ticks |
|---|---|---|---|
| 7 | 2.0 ms | 285 us | 9885 |
| 8 | 2.3 ms | 282 us | 10408 |
| 10 | 3.3 ms | 326 us | 3211 |
| 20 | 9.0 ms | 448 us | 8 |
| 50 | 18.4 ms | 368 us | 2 |

So the cost is **iterations x ~280-450 us with a near-zero intercept**: a hard
problem pays both more iterations and somewhat dearer ones. Two consequences:

- `qp_max_iter` IS a genuine time bound, provided it is sized with the *worst*
  per-iteration cost (~450 us) and not the nominal (~280 us). A cap of 20 bounds the
  solve near 9 ms, not 5.6 ms.
- It also explains the 93 ms worst case arithmetically: 200 iterations (the warm
  solve and its cold retry each burning a cap of 100) at ~465 us is ~93 ms.
- **Build targets are not the lever, measured.** Both halves came out null, so the
  remaining cost is algorithmic rather than a missed compiler flag:
  - `-march=native -mtune=native` on this package (`PAT_ARCH_FLAGS`, empty by
    default) moves nothing at tick level — five paired runs scattered either side
    of zero. Only `buildmodel` improved (0.5 → 0.35 us/node), which is ~2% of the
    tick. MuJoCo, acados, HPIPM and BLASFEO are all precompiled `.so`s, so these
    flags reach only the ~13% of the tick that is this package's own code.
  - `HPIPM_TARGET=X64_INTEL_HASWELL` in place of `GENERIC`, compared as the same
    binary against two ABI-identical acados prefixes with byte-identical BLASFEO
    targets: ~3% of the QP solve, ~2% of the tick, inside the noise. BLASFEO
    already carries the AVX2/FMA kernels; HPIPM's target only tunes its glue. The
    `HPIPM_TARGET` build arg exists for a Jetson retest but defaults to `GENERIC`.
  - What is left for the solve is therefore `N: 40`, the RTI split, or a smaller
    QP -- not the toolchain.
- **Realtime scheduling is available but off by default.** The control loop runs on
  its own thread woken against an absolute deadline, and `rt_priority` /
  `lock_memory` (`arm_common.yaml`) and the per-arm `rt_cpus` (`nmpc.yaml`) turn on `SCHED_FIFO`, `mlockall` and core
  pinning. They default to off so enabling them stays a deliberate, measurable
  change, and a refused policy logs once and keeps running rather than failing to
  start. See "Realtime scheduling, measured" below.

Cleared, and worth knowing about because each was invisible rather than noisy:

- **The control loop's inputs arrive without a shared lock.** The tick used to hold
  one mutex across its whole body, including both publishes. That costs nothing
  today — `rclcpp::spin()` is single-threaded, so the lock is uncontended and it is
  the executor that serialises the callbacks — but a tick moved to `SCHED_FIFO`
  blocking on a lock a normal-priority subscription callback holds is priority
  inversion, and the control thread would then wait on the scheduler. The three
  inputs now arrive through `SeqlockMailbox` (`rt_mailbox.h`): each callback
  publishes one whole fixed-size POD snapshot, the tick copies whichever is current
  without waiting, and a read that loses its race leaves the loop on its previous
  value rather than blocking for a fresh one. Measured at 10x the production rate:
  zero torn reads, zero give-ways, zero allocations.

  The tick also no longer writes back into the setpoint it reads. Seeding the
  hold-pose used to have the control loop assign `ee_x_`/`ee_y_`, making it a second
  producer on state the subscription owned; the desired pose is now the loop's own,
  taken from the mailbox when a setpoint exists and seeded from the measured pose
  when none ever arrives.

- **The tick no longer publishes, logs, or allocates.** Both publishes went through
  `rclcpp::Publisher::publish`, which depending on the middleware can allocate, take
  a lock or touch a socket, and the tick carried six `RCLCPP_*` sites, which format
  and write. Output now goes into `SpscRing` queues (`rt_mailbox.h`) that a drain
  timer publishes from, the log sites became atomic counters and a queue of mode
  events that the 1 Hz report turns back into the same log lines, and the state
  vectors are members rather than per-tick `VectorXd` locals.

  Queues rather than a latest-value mailbox for the output, because a dropped
  torque leaves the actuator on the previous command for an extra period; a refused
  push is counted and reported as an overflow rather than passed over. Mode
  transitions are queued for the same reason the report cannot just sample `mode()`
  at 1 Hz: a transition that came and went inside a window would be invisible.

  **The torque command does NOT go through the queue — it is published from the
  tick, because the queue was the wrong answer for it.** Publishing asynchronously
  costs actuation latency: a command computed at *t* waits for the next drain. That
  is inherent, and it is worse in kind than compute, because the NMPC models
  neither but has ten times the headroom for one and none for the other.

  So `publish()` was measured instead of assumed. Over **61,711 calls on mains**
  it costs **14.6 us on average and never exceeded 252 us** (`ee_pose`: 18.2 us,
  worst 308 us); timed from the control thread after the change, 18-23 us mean and
  88 us worst. Against that, queueing it cost 0-1000 us of delay on every single
  command. Publishing inline is roughly fifteen times cheaper than the latency it
  removes, so the rings, the fast poll and the planned semaphore-signalled
  publisher thread were all solving a problem that did not exist.

  `ee_pose` keeps its queue, drained at the control rate, because that one is
  telemetry and a period of delay costs nothing. The output also became more
  regular: inter-message spacing on the shared `torque_command` topic went from
  `std dev 4.4 ms` (both arms bursting when a shared poll fired) to **0.24 ms**,
  since each arm now publishes at its own tick instant.

  Two things make the inline publish safe to do from the control thread. The
  message is a reused member: the obvious version assigns `name`, which copies a
  vector of `std::string` every tick. And the stamp comes from `clock_gettime`
  rather than `get_clock()->now()`, because with `use_sim_time` the rclcpp clock
  takes a mutex the `/clock` subscription also takes — the exact inversion this
  work removes. That stamp is therefore wall-clock time, not the simulator's
  `/clock`; no consumer reads it, since `pat_simulation` and `pat_telemetry`
  both match on name.

  **A stalled subscriber does not stall the loop, and that is measured.** The
  hazard is specific: a reliable writer blocks up to `max_blocking_time` (100 ms by
  default, so ten missed deadlines) once its history fills and the reader stops
  acking. With `simulation_node` SIGSTOPped for 12 s mid-run:

  | | tick mean | publish mean | publish worst | deadline misses | skipped |
  |---|---|---|---|---|---|
  | before | ~840 µs | 17 µs | 76 µs | 0 | 0 |
  | **subscriber frozen** | ~1200 µs | 60 µs | **418 µs** | **0** | **0** |
  | after | ~860 µs | 18 µs | 67 µs | 0 | 0 |

  The loop held 99 ticks every window throughout, and `deadline misses 0 (longest
  run 0) | skipped periods 0` was the only value any window reported. Publish cost
  roughly triples and the tick mean rises ~40%, both bounded and both well inside
  the period.

  **`KEEP_LAST` is what makes it safe**, so the torque publisher now states its QoS
  explicitly instead of inheriting it: `KEEP_LAST` overwrites the oldest unacked
  sample and never waits, where `KEEP_ALL` would block. The elevated cost under a
  stall is reliability bookkeeping — heartbeats and retransmission tracking — not a
  stall. Changing that publisher to `KEEP_ALL` would put a 100 ms block on the
  control path.

  The caveat that remains: these are Fast DDS, two small messages, and a subscriber
  on the same host reaching it over shared memory. The `pub_torque_`/`pub_eepose_`
  statistics stay on the report line so this is a number to read on the Orin,
  against a real driver node, rather than one to assume carries over.

  The statistics went the same way and **the node now holds no mutex at all**. The
  tick owns the `PhaseStat`s, the deadline counters and the controller's profile,
  publishes a copy of all of it each time round, and clears them when it sees the
  report ask through an atomic flag — so every write stays on one thread and the
  report can never print a window a reset half-cleared. `ArmNMPC::snapshotProfile`
  and `formatProfile` split the old `profileReport()` into the copy (cheap, on the
  control thread) and the formatting (allocates, off it).
- **Realtime scheduling, measured: `SCHED_FIFO` is worth nothing on an idle box and
  halves the tail on a contended one.** Which is the deployment case, so it earns
  its place — but only once something else is competing for the core.

  The experiment: each arm's control thread pinned to ONE logical CPU (`rt_cpus:
  [4]` / `[6]`) with a `SCHED_OTHER` spinner pinned to that same CPU, so the two
  must timeshare. The SMT sibling is left idle deliberately — a spinner there would
  add SMT resource contention, which no scheduling policy can fix, and muddy an
  experiment about scheduling. Governor `performance`, 130 W adapter, interleaved,
  policy verified from each run's own log before reading its timings:

  | | p95 L/R | max L/R |
  |---|---|---|
  | no load, normal priority | **2229 / 1685** | 3027 / 2072 |
  | no load, FIFO 80 | 2334 / 2159 | 3778 / 2441 |
  | load, normal priority (round 1) | **5120 / 6584** | 6735 / 9960 |
  | load, FIFO 80 (round 1) | **3042 / 3374** | 3137 / 4084 |
  | load, normal priority (round 2) | **7062 / 6376** | 8167 / 6855 |
  | load, FIFO 80 (round 2) | **3127 / 3454** | 3549 / 4498 |

  Contention costs **3.2x on p95** at normal priority (2229 -> 7062) and **1.3x**
  under FIFO (2334 -> 3127). FIFO halves p95 and max in 4 of 4 pairs, both arms,
  both rounds, and brings the loaded tail back to within ~35% of its unloaded
  value. It also replicates on battery and on a 15 W supply, so it is not an
  artefact of one power state.

  It is not free: with nothing competing, FIFO is ~6% worse on the mean and 5-28%
  worse on p95, presumably by giving up CFS's placement heuristics. So this is a
  trade that pays off only under load — which is why `rt_priority` defaults to 0
  and the deployment config, not the dev default, is where it should be set to 80.

  **Core pinning matters for a different reason, and only on an asymmetric host.**
  Linux's realtime scheduler places by priority and by which CPU is free, with no
  notion of the core-capability asymmetry CFS handles through Thread Director, so an
  unpinned FIFO thread lands wherever and stays. On battery that was CPUs 16-19,
  all E-cores, for both arms, and the mean tick doubled (1080 -> 2118 us); pinning
  recovered all of it. On mains the placement is just as arbitrary (one arm on an
  E-core, one on a P-core) and costs nothing, because an E-core at its full 3.7 GHz
  handles this tick about as well as a P-core. The 2x was the battery cap biting
  the E-cores, not an E-core penalty on its own. The Orin's cores are homogeneous,
  so that asymmetry does not transfer, but pinning and `isolcpus` there are the
  same control, and `rt_cpus` is cheap insurance on any power- or thermally-limited
  machine.
- **The dev container can now request a realtime policy.** `docker-compose.yml`
  grants `ulimits: {rtprio: 99, memlock: 268435456}`. Deliberately **not**
  `cap_add: [SYS_NICE]`: `user:` runs the container as a non-root user, whose
  effective capability set is empty, and a capability in the bounding set is not
  granted to a non-root process without ambient capabilities — `cap_add` would look
  like it worked and do nothing. `RLIMIT_RTPRIO` is what works unprivileged, and
  `chrt -f 99 true` now succeeds with `CapEff: 0000000000000000`, which is the proof.
  `CAP_SYS_NICE` is only needed to exceed the rlimit, renice negatively, or change
  another process's policy. `CONFIG_RT_GROUP_SCHED` is unset on the host, so there
  is no cgroup RT budget to fight; cgroups are v2, so `--cpu-rt-runtime` is
  unusable regardless.

  `memlock` is 1 GiB, which has to clear the node's **virtual** size (~750 MB), not
  its ~33 MB resident set: the kernel admits an `MCL_CURRENT` `mlockall` by testing
  `RLIMIT_MEMLOCK` against `total_vm`, and it does that even with `MCL_ONFAULT`,
  which only changes how much memory ends up pinned afterwards. So the limit is an
  admission threshold rather than a reservation — with `ONFAULT` the two arms
  together pin ~45 MB, per `/proc/meminfo`'s `Mlocked`. Check `Mlocked` and not the
  process's `VmLck`: that counts the VMAs *marked* for locking, which with
  `ONFAULT` is the whole address space and reads as ~700 MB per node.
- **MuJoCo's own logging no longer runs from the tick.** Its default warning hook
  appends to `MUJOCO_LOG.TXT` -- a file write from a path that fires exactly when
  the solver is struggling -- and its default error hook calls `exit()`, killing a
  process mid-motion with a torque latched in the actuators. Both are now ours:
  warnings are counted with a fixed message buffer and surface on the report line,
  and an error throws so the existing guard turns it into safe-mode damping. The
  file is no longer created by a full run. `pat_simulation` keeps MuJoCo's defaults
  and is not affected by this (it is removed at deployment).
- **Throttled log messages were permanently suppressed.** All five
  `RCLCPP_*_THROTTLE` sites were gated on the node clock, which was frozen at zero
  with `use_sim_time:=true` before the simulator published `/clock`, so each fired
  once and then went silent for the rest of the run -- including "waiting for
  joint_states" and the dropped non-finite-measurement warnings. They now throttle
  against a steady clock; the startup warning repeats every 2 s as intended.
  `header.stamp` on `torque_command` is wall-clock time, set with `clock_gettime`
  by the tick that computed it; `ee_pose` is stamped from the ROS clock, which in
  simulation is the simulator's `/clock`.
- **The trust-region loop allocated a 3-vector per stage**, i.e. N per tick.
  Hoisted to a member: 1850 -> 1809 allocations per tick, and paired runs put the
  mean 81 us lower with `qp_iter` and tracking unchanged.

## Getting this onto the Orin, in this order

Measure before changing anything. Every tail this loop has had turned out to be
clocks or power -- the governor, a battery cap, a 15 W charger -- and none of it
was visible without measuring. The kernel work is last because nothing yet
observed justifies it.

**0. Retire the arm64 risk first, on any arm64 box, before the Orin exists.**
The deployment carries two independent unknowns -- *does this code build and
compute correctly on aarch64*, and *is the Orin fast enough* -- and only the second
one needs an Orin. The first can be settled now on anything arm64 (a DGX Spark, a
Grace box, a Pi 5, a cloud arm64 instance), natively, which is both faster and more
trustworthy than cross-building under QEMU.

```bash
# on the arm64 host. Orin's flags, NOT the host's -- see the warning below.
docker build -f docker/Dockerfile --target runtime \
    --build-arg BUILD_TESTING=ON --build-arg BUILD_JOBS=8 -t pat:arm64-check .
docker run --rm pat:arm64-check bash -lc '/ws/build/pat_arm_control/test_pat_arm_control'
docker run --rm pat:arm64-check bash -lc \
  '/ws/install/pat_arm_control/lib/pat_arm_control/nmpc_bench --ticks 5000 --out /tmp/a.csv'
```

The test suite is the prize, not the benchmark. It is the only thing that checks
the *numerics* on aarch64: the fidelity tests compare the linearised model against
MuJoCo's own dynamics at tight tolerances, so NEON codegen or different FMA
contraction would show up there and nowhere else. It also exercises the arm-only
C++ hazards that are silent on x86 -- `char` is unsigned by default on ARM and
signed on x86-64, and alignment assumptions are stricter. `BUILD_TESTING` is an
ARG precisely so this is possible without editing the Dockerfile; it stays `OFF`
for a deployment image, where a gtest binary has no business.

**What this does NOT tell you is anything about speed.** A DGX Spark's GB10 is
Cortex-X925/A725 (Armv9.2-A, ~140 W); the Orin is Cortex-A78AE (Armv8.2-A,
15-60 W). Measured, so the trap is concrete rather than hypothetical:
`nmpc_bench` reports **753 us mean / 888 us max** on the GB10 against **977 /
1630** on the x86 dev laptop. The modern big core beats the laptop, as expected,
and the A78AE will not — so reading "fast enough" off a run like that would be
exactly backwards. It also says nothing about the thermal and power behaviour that this
project has repeatedly found to dominate the tail, nor about the Jetson-only RT
kernel. Build it, run the tests, note that `nmpc_bench` produced a parseable CSV,
and throw the timings away.

**The trap:** never let `-mcpu=native` or `-march=native` reach a build on a
non-Orin arm64 host, and do not set a host-specific `BLASFEO_TARGET` there. Native
on an Armv9 box emits instructions that **SIGILL on the Orin**. Building *for*
Cortex-A78 and running that binary on a newer core is fine and is the test you
want; the reverse is not. `PAT_ARCH_FLAGS` defaults to `-mcpu=cortex-a78` for
arm64 and is never `native`, which is the whole reason it defaults that way.

**1. Get the number.** `nmpc_bench` exists so this is one command with no ROS
graph, no DDS, no simulator and no X11. It is in the `runtime` image already:

```bash
/ws/install/pat_arm_control/lib/pat_arm_control/nmpc_bench --ticks 20000 --out /tmp/orin.csv
tools/nmpc_timing/plot_trace.py /tmp/orin.csv      # same CSV the node's trace writes
```

Compare against this laptop's figure from the same binary: **mean 971-977 us per
tick, 7.0 QP iterations, ~105 us per iteration**. The research brief extrapolates
an Orin at 1.5-3x a desktop; at 3x the mean becomes ~2.9 ms, which still fits a
10 ms period, and this is the measurement that confirms or kills that. Set
`jetson_clocks` and MAXN FIRST (step 2) or the number is meaningless.

Caveat on what it measures: the plant is the controller's own model, the base is
fixed, the setpoint does not move, and nothing competes. So it is steady-state
compute cost -- ideal for comparing machines, and deliberately not the tail. QP
iterations come out a flat 7.0 where the live node sees a mean of 8.1 with a max
over 20, because the tail comes from setpoint transients and system interference
that this does not reproduce. For that, run the full stack.

**2. Clocks and power, before any timing.** `sudo nvpmodel -m 0` (MAXN) and
`sudo jetson_clocks`, then confirm. This is the Orin's equivalent of the governor
and the charger, and on this laptop those two were worth 1.5-3x on the tail
between them. Re-run step 1 after.

**3. Build the deployment image for the Orin specifically.** Step 0's build was
deliberately conservative so the binary would run on any arm64 host; this is the
one that targets this chip. `PAT_ARCH_FLAGS` already defaults to
`-mcpu=cortex-a78` for arm64 (Orin is Cortex-A78AE), so the only thing to add is
BLASFEO's target. Its arm64 default is deliberately left at
`ARMV8A_ARM_CORTEX_A57`, which is ARMv8.0-A and runs anywhere; A76 is ARMv8.2-A
and would SIGILL on an older arm64 board, so raising it is opt-in and belongs
here rather than in step 0:

```bash
docker buildx build -f docker/Dockerfile --target runtime --platform linux/arm64 \
    --build-arg BLASFEO_TARGET=ARMV8A_ARM_CORTEX_A76 \
    -t mujoco-pat:runtime-arm64 .
```

Expect little: the same class of flags moved nothing measurable on x86 (see
"Settled by measurement"). The point is not leaving the target unstated.

**4. Realtime scheduling, which is a config change and not a kernel one.** Set
`rt_priority: 80` in the deployment `arm_common.yaml` and the per-arm `rt_cpus`
in its `nmpc.yaml`, and
grant the limits -- `ulimits: {rtprio: 99, memlock: <clears VmSize>}`. It is
`RLIMIT_RTPRIO` that permits `SCHED_FIFO` for an unprivileged user, NOT
`CAP_SYS_NICE`, and `cap_add` is inert when the container runs as a non-root user.
Confirm `grep RT_GROUP_SCHED /boot/config-$(uname -r)` is unset, as it is on the
dev host, or a cgroup RT budget will fight the policy. Check the node's own first
report line says `SCHED_FIFO priority 80` -- it degrades to normal priority and
says so rather than failing to start.

**5. Only then consider a realtime kernel.** Pin JetPack R36.4.x: R36.5 has no
published RT packages. `sudo apt install nvidia-l4t-rt-kernel` via OTA, keep the
generic kernel as a boot entry, and **validate Ethernet and USB on the RT kernel
immediately** -- that is the known risk, and a headless board that loses its
network is a reflash. `isolcpus` / `irqaffinity` / `kthread_cpus` on the kernel
command line reserve the control cores properly, which `rt_cpus` only approximates
from userspace. Then `cyclictest --mlockall -p 80` pinned to those cores, for
hours, under representative load -- not idle, which measures nothing.

The honest prior: on this laptop `SCHED_FIFO` is worth nothing idle and halves the
p95 under contention, and `cpu ~= wall` through every spike, so there is still no
evidence of preemption or wakeup latency costing anything. A kernel would address a
problem not yet observed. Revisit it only if step 4 leaves a tail that `cpu` versus
`wall` shows is scheduling rather than compute.

