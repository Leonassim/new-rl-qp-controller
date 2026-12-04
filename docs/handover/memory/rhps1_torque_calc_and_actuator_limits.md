---
name: rhps1-torque-calc-and-actuator-limits
description: "Hand-calculated knee torque estimates on RHPS1, real actuator limits (continuous/peak), backdrivability open question, and the sim-vs-real effort_limit mismatch for the RL policy"
metadata: 
  node_type: memory
  type: project
  originSessionId: 130c6a30-210b-4529-b130-d55c89da01d8
  modified: 2026-08-06T05:38:16.811Z
---

Separate topic from [[rhps1-torque-debug]] (which is about the *measured/telemetry* torque reading as 0 via bodystat) — this is *calculated/expected* torque and the actuator's real limits, done by hand (not via PD gains, not via MuJoCo), from a handover note written 2026-08-06 on the dev PC about work on the robot PC.

## Static knee torque estimate

Formula: `τ_knee = (mass_above_knee / 2) · g · |x_CoM_above − x_knee|` — only the horizontal CoM offset matters (GRF is vertical); mass below the knee is excluded.

| pose | knee torque |
|---|---|
| training init pose (KNEE_P = 0.40 rad) | **23.1 N·m** |
| pose observed on the real robot (KNEE_P=1.00469, ANKLE_P=−0.614383, CROTCH_P=−0.2206 rad, pelvis tilted −9.70°) | **41.0 N·m** |

**Not directly comparable** — different pose families (pelvis tilt, arm position differ). A "what q_init gives 40 N·m" query in the flat-sole training family gave ≈59.6° flexion — this does **not** match the 41 N·m at 57.6° from the real pose, precisely because the pose families differ. Don't mix the two; if the number is decision-relevant, redo the calc in the exact target pose.

## Real knee actuator limits (Léo's corrected values — the calibration doc is wrong)

Calibration doc says Cl=1.03 A, Pl=2.03 A — **wrong**, corrected values are **Cl = 1.01 A, Pl = 2.01 A**.

- N (gear ratio) = 210, Kt = 0.101 N·m/A
- τ continuous = 210 × 0.101 × 1.01 = **21.4 N·m**
- τ peak = 210 × 0.101 × 2.01 = **42.6 N·m**, allowed for `PL[2]` = **23.5 s**

So the real observed pose at 41 N·m sits at **1.9× continuous**, just under peak, and only holds within the 23.5 s peak window.

## Open question: backdrivability

If the robot held that 41 N·m pose **longer than 23.5 s**, something other than pure motor torque is helping — reducer backdrivability. Model: `η_b = 2 − 1/η_f`, required current `i = τ_load·η_b/(N·Kt)`, self-locking at `η_f ≤ 0.5`. A confirmed hold beyond 23.5 s at 41 N·m bounds `η_f ≤ 0.677`.

**Not measurable without current readout** (Léo doesn't have current access — this is exactly the motivation behind [[rhps1-torque-debug]], the bodystat=0 investigation). Proposed but **not executed** protocol: time a sustained hold beyond 23.5 s at progressively more flexed poses, see where it fails. **Only attempt with Léo's explicit agreement, robot secured** — see [[rhps1-working-rules]].

## Sim-vs-real effort_limit contradiction (open, keep in mind)

Training-side knee `effort_limit` = **70 N·m**, i.e. 3.3× the real continuous rating of 21.4 N·m. The torque penalty during training is expressed as the ratio `|τ|/effort_limit`, so a training-side "1.0" means 70 N·m. On the real knee: 21.4 N·m → ratio 0.31, peak 42.6 N·m → ratio 0.61. **A policy that looks "at the limit" in sim is well above what the real actuator can sustain continuously.** Relevant to any RL policy deployment decision on the real robot — check this ratio before trusting a policy's torque headroom.

Also: `armature` in the MuJoCo model is still a placeholder at 1.0 (real knee value is 0.10672, in the calibration doc) — to be applied deliberately along with a retrain, not casually.
