# Logbook Entry 12

First meeting: October 14, 2026
Organization: USYD
Supervisor: Xiaofeng Wu

## Objectives

<aside>
💡

Bullet-point summary of goals and tasks for the current period, based on the previous discussion with the supervisor and the scheduled activities. (max 50 words)

</aside>

- Disturbance observer and sensor models
- Base state estimator
- Trajectory following and teleoperation
- Baseline controllers (OMPC, SMC) and a thesis evaluation pipeline
- Live-stack evaluation and Jetson benchmarking

## Activities Performed

<aside>
💡

Describe what was done, including coding, testing, designing, researching, meetings,
etc.) (max 50 words)

</aside>

- Sensor suite with configurable noise and disturbance models
- Momentum disturbance observer (real-time compatible); drag recovery 95-106%, model error costs 2.14 mm of which feedforward recovers 1.96 mm
- Extracted `pat_rt` realtime helpers; IMU-driven error-state EKF with delayed-measurement replay, run by `nav_node` on its own thread, with almost no cost to arm accuracy
- Trajectory following with a preview window; teleoperation node
- Ported baseline controllers (OMPC, SMC) and refactored for a common structure
- Thesis evaluation pipeline, flight-sensing state sources, joint Kalman filter, `pat_sensors`
- AVGS-type relative navigation sensor; replotted figures
- Live-stack evaluation harness on the DGX (222 trials), each scored against an offline twin
- Joint Kalman filter wired into the arm node; raw (no-estimator) navigator for the live stack
- QP iteration cap (20) on both NMPCs; LMPC retuned (N 24)
- Jetson Orin Nano benchmark against the DGX
- Fixed the LMPC's initial joint velocity (was zero), reran all studies
- Reaction-torque and bus-momentum figures; scene renders; settings tables

## Meeting Minutes

<!-- TODO: add meeting notes -->

## Data / Results / Plots / Diagrams / Equations

<aside>
💡

Plots, pictures, logs, diagrams or equations relevant to the work (max 100 words)

</aside>

- Thesis figures in `docs/assets/thesis/`, tables in `docs/assets/thesis/tables/`
- Live circle RMSE (mm), live vs twin: SQP 2.52 vs 2.90, LMPC 1.89 vs 2.07, OMPC 2.21 vs 2.57, SMC 2.03 vs 2.32
- Control tick, DGX vs Orin Nano (µs):

    | | mean | p99 | longest | ticks > 10 ms |
    |---|---|---|---|---|
    | SQP-NMPC | 697 / 3042 | 2692 / 11749 | 4251 / 17641 | 0 / 843 |
    | LMPC | 550 / 2425 | 2455 / 10965 | 3231 / 13868 | 0 / 1234 |
    | OMPC | 3 / 15 | 4 / 19 | 87 / 1831 | 0 / 0 |
    | SMC | 3 / 16 | 4 / 20 | 86 / 81 | 0 / 0 |

- The Orin Nano gave identical control outputs to the DGX, tick for tick, in all 132 cells
- LMPC initial-velocity fix: rectangle RMSE under 0.1 N·m disturbance 298 → 170 mm, 3× circle 137 → 73 mm

## Observations and Reflections

<aside>
💡

What worked, what didn’t, any insights gained, changes in direction, challenges, new literature etc. (max 100 words)

</aside>

- The AVGS-type sensor improved base position from 12.5 mm to 2.4 mm; the estimator is limited by the sensor, not its tuning
- Total momentum is conserved on the frictionless table; the base yaw drift is the reaction to the arms
- Feedforward from the observer is bounded by velocity-sensing noise
- Live results sit within the offline twin's spread, so the bench is a fair stand-in for the full ROS stack
- Every overrunning tick was a failed QP solve plus its cold-start retry, so capping QP iterations bounds the longest tick
- The Orin Nano is about 4.4× slower than the DGX: the closed-form laws fit easily, but the NMPCs overrun at the current horizon and cap

## Problems Encountered

<aside>
💡

Any bugs, hardware issues, theoretical blocks, etc. (max 50 words)

</aside>

- Cold-start EKF dominated errors until a warm-up phase was added
- A bench bug silently ignored zero base damping
- LMPC cannot do the 3x circle without entering safe mode
- Uncapped failed solves overran the period live (SQP 16 ms, LMPC 27 ms)
- The live recorder scored on measured joints, so encoder noise counted as tracking error; now scored on true joints
- The LMPC started its QP with joint velocities at zero

## Next Steps / To-Do List (max 50 words)

<aside>
💡

List specific tasks for the next session. Any required resources or support needed (e.g.
hardware, software, tech. support, etc.)

</aside>

- Revise the thesis draft with the rerun results
- Fit the NMPCs on the Orin Nano: a lower QP cap (forced worst case allows 8-9), cold-start-only QPs, or a shorter horizon
- Investigate the live LMPC under link-mass error
- Retune base station-keeping for the 49 kg bus

## Appendices / Reference Notes (optional)

<aside>
💡

(Include any resources, references, links, more results or literature notes here)

</aside>

- Jetson comparison: `data/thesis_eval/machines/compare_dgx_n24_orin_nano.txt`, `tools/jetson_bench/QUICKSTART.md`
- Live evaluation: `tools/thesis_eval/live/`
