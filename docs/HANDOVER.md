# Hand-over

The state of MuJoCo-PAT at the end of the thesis (December 2026), for whoever
picks it up next: what was shown, where everything is, what will surprise you,
and what is left to do. The release is tagged `v1.0-thesis` on `main`.

## What the thesis showed

The question was which task-space controller to put on PAT's two planar arms,
and whether it is ready for hardware. Four controllers were compared: SQP-NMPC,
LMPC (iterative-linearisation NMPC), OMPC and SMC. They were tested on a
deterministic bench, on the live ROS 2 stack (flight sensors through the IMU
EKF, scored on true state), and on a Jetson Orin Nano.

- **SQP-NMPC is the most accurate** on every trajectory up to 3× speed: 0.32 mm
  RMSE on the circle, 0.48 mm on the sharp-cornered rectangle, where the others
  get 20–33 mm. It is the only law that enforces the joint box. It also holds
  its lead under disturbance, model error and flight sensing. It is not the best
  on a plain 6 cm step (OMPC is), and its hard torque rows go infeasible from
  about 3× speed, where it falls back to safe mode.
- **The result holds live.** With flight sensing at real time, every controller
  lands at about 2–2.5 mm on the circle, the estimate's own error. On the
  rectangle, SQP-NMPC stays at 2.6 mm while the others stay at 21–33 mm. Live
  results match their offline twins to within 15% on both shapes
  (`tab_live_accuracy`).
- **Timing.** On the dev box and the DGX every law fits the 10 ms period with at
  least 6× headroom. The Orin Nano is about 4.4× slower and needs a cold-start
  QP setting to fit; see below.

The numbers and the figures they come from are in
[`tools/thesis_eval/README.md`](../tools/thesis_eval/README.md), under "Findings".

## Where everything is

| What | Where |
|---|---|
| The controller comparison: studies, tuning, figures, tables | [`tools/thesis_eval/`](../tools/thesis_eval/README.md) |
| Study data (summaries, manifests, the per-tick records the figures draw) | `data/thesis_eval/` (`tuned/` is what the thesis reports) |
| Live trials (reports and summaries; the per-tick records stayed on the DGX) | `data/thesis_eval/live/main/` |
| DGX vs Orin Nano timing | `data/thesis_eval/machines/`, [`tools/jetson_bench/QUICKSTART.md`](../tools/jetson_bench/QUICKSTART.md) |
| Figures and LaTeX tables, as used in the thesis | `docs/assets/thesis/` (`tables/`, `poster/`, `shipped/`) |
| Scene renders | `tools/render/` |
| Weekly logbooks | `docs/thesis/logbooks/` |
| Why the code is the way it is | [`DESIGN_NOTES.md`](DESIGN_NOTES.md), [`REALTIME.md`](REALTIME.md) |

**Data that is not in git:**

- The per-tick records of the live trials and the Jetson runs are large and can
  be regenerated, so `data/thesis_eval/.gitignore` keeps them out.
- `live/derive.py` has already turned them into the small tables the figures
  need, so every figure renders from a clone.
- The raw Orin Nano results were archived separately as
  `orin_nano_results.tar.gz` (about 100 MB, kept by the author). Ask for it if
  you need tick-level Jetson data.

**Regenerating the figures.** Use the venv steps in
[`tools/thesis_eval/README.md`](../tools/thesis_eval/README.md), section 2.
They read only committed CSVs.

## Things that will surprise you

1. **The committed controller YAMLs are not the thesis tuning.**
   - `config/nmpc.yaml` etc. are the "shipped" values.
   - The thesis reports the "tuned" variant: `tools/thesis_eval/tuned.json`'s
     `--set` overrides applied on top (for SQP-NMPC: N 24, Ts 0.033, QP cap 20,
     new weights). `contact_bench` takes them through `--set`, and the live
     driver writes them into each trial's parameter files.
   - Tuned SQP-NMPC is about 5× more accurate than shipped (geometric-mean RMSE
     1.6 mm against 8.8 mm).
   - Promoting the tuned values into the YAMLs is the first open item below.
2. **The real arm's torque limit is unknown.**
   - The controllers assume 0.25 N·m per joint (`model_tau_max`).
   - The simulated motors allow ±10 / ±5 N·m (`ctrlrange` in the xacro).
   - Everything, including the SQP trust region and the torque constraints,
     scales off `model_tau_max`.
3. **GNC is tuned for a 15 kg chaser.** The bus is 49.22 kg. Don't run
   station-keeping alongside the arm controllers in any case, because the arm
   controllers model a free-floating base.
4. **`observer.ff_gain` ships at 0 and must stay there** until the real encoders'
   velocity noise is characterised. At 0.01 rad/s the estimate noise alone would
   saturate the feedforward cap.
5. **The shipped-variant studies are stale.** They ran on an earlier
   relative-navigation profile (15 mm, 2 Hz, 0.5 s) and were not rerun.

## Open problems, roughly in priority order

1. **Pick deployment settings and commit them.**
   - Promote `tuned.json` into the YAMLs. Doing so changes the meaning of the
     "shipped" variant, so update `studies.py` and rerun.
   - Make the Orin-safe QP setting the default on the Jetson: cold start, no
     retry, caps 17 (SQP) / 18 (LMPC). Measured, it removes every overrun at the
     same accuracy ([`REALTIME.md`](REALTIME.md)).
   - Rebuild the Orin image with `-mcpu=cortex-a78`; the measured one had no CPU
     flags.
2. **Hardware.**
   - Write the driver nodes against the topic contracts in
     [`CLAUDE.md`](../CLAUDE.md#ros-2-topic-contracts): mocap, IMU, arm encoders
     and motors, thrusters.
   - Settle the torque limit (item 2 above).
   - Characterise encoder velocity noise, which unlocks `ff_gain`.
3. **NMPC feasibility at speed.**
   - From about 3× speed the hard torque rows go infeasible.
   - Soft torque rows are the obvious fix, but they are fragile on aarch64
     ([`DESIGN_NOTES.md`](DESIGN_NOTES.md#settled-by-measurement--dont-redo-these)),
     so rerun `DISABLED_ConstraintStudy.Ladder` on both architectures before
     changing anything.
   - A non-uniform horizon grid is the other candidate.
4. **GNC.** Retune the PID and `planar_dynamics.hpp` for 49 kg, then LQR/MPC
   (the recipe is in CLAUDE.md).
5. **SMC.** `ρ` and `ε` are VORTEX's values. Shipped, it rails the torque limit on
   99.7% of joint-ticks; `tune.py` found usable values for the thesis.
6. **Smaller items.**
   - Joint velocity limits have no model source.
   - The teleop box should be mirrored per arm.
   - `IManipulator` in `pat_robotics` is an unimplemented interface.
   - `ee_target_publisher` should be replaced by a real mission planner. The
     `ee_trajectory` topic is already the interface.
   - The partner-arm, step, joint-disturbance and exact-state studies have no
     live form yet.
   - The full list of known limitations is in [`DESIGN_NOTES.md`](DESIGN_NOTES.md).

## Roadmap

| Phase | Features | Status |
|---|---|---|
| MVP | Rendezvous, PID GNC, direct navigation, the interfaces | done |
| 2 | EKF and IMU-EKF navigation; dual-arm task-space NMPC (SQP and LMPC), OMPC, SMC; disturbance observer; trajectory following and teleop; thesis evaluation | done |
| 3 | Deployment settings; hardware drivers and the first hardware trials; Jetson deployment; GNC retune for the real bus; mission planner; `pat_vision` CV pipeline | next |

## Licence

Apache-2.0 ([`LICENSE`](../LICENSE)), for every `pat_*` package and the tools.
[`NOTICE`](../NOTICE) lists what keeps its own terms:

- the AgileX Piper arm meshes (from AgileX's public repository);
- the PAT digital twin viewer in `src/PAT_digital_twin-main/` (MIT).

Keep `NOTICE` up to date when adding third-party material.
