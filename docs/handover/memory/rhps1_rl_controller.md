---
name: rhps1-rl-controller
description: "Architecture and gotchas of the NewRLQPController / rl_controller mc_rtc controller for RHPS1 — arming, QP vs bypass command paths, torque-feasibility projection, install pitfall, and RL deployment pipeline"
metadata: 
  node_type: memory
  type: project
  originSessionId: 130c6a30-210b-4529-b130-d55c89da01d8
  modified: 2026-08-06T05:38:33.917Z
---

From a 2026-08-06 handover note (written on the dev PC, about the robot PC). Sources: `~/src/rl_controller` (build `~/build`, install `~/install` — `~/mc-rtc-superbuild/build` is only CMake plumbing on the robot PC).

## Arming and command paths

- The policy is **armed from the GUI** (`ARM policy` / `HOLD (disarm)`), never on load — this is deliberate, it's the primary safety mechanism. See [[rhps1-working-rules]].
- `reset()` refuses to start if no floating-base observer is in the pipeline.
- Two command paths, selected live by the GUI's **`use_QP`** toggle:
  - **QP active**: `q_rl` is the target of an integrated `PostureTask` in `FeedbackType::OpenLoop`. The controller's own `kp_`/`kd_` gains are unused on this path.
  - **QP bypassed**: `q_rl` goes straight to the servo (in mc_mujoco sim, gains are 20000/400, see `PDgains_sim.dat`).

## Torque-feasibility projection (NewRLQPController.cpp)

`budget = ratio · effort_limit`, `v_term = kd(qd* − q̇)`, then `q* ∈ [q + (−budget−v_term)/kp, q + (budget−v_term)/kp]`.

Two hard-won lessons:
1. The finite difference must be taken between two **raw** targets (`qTargetPrev_ = qTarget`, never the projected target) — otherwise it runs away.
2. The projection is **invalid under QP** (the torque↔position identity only holds if the downstream plant IS that PD). It's disarmed by the QP-active check, and that check is redone **on every call** because the GUI can flip the toggle live.

## Known install pitfall

`etc/NewRLQPController.in.yaml` has `default_policy_index: 0` in sources; the installed copy `~/install/lib/mc_controller/etc/NewRLQPController.yaml` must be set back to **2** after **every** `cmake --install`. Easy to silently regress after a rebuild.

## RL deployment pipeline (training happens elsewhere, context only)

- Training runs on the dev PC (`~/mjlab-rhps1`), not the robot PC. Pipeline: mjlab-rhps1 → ONNX exported next to each checkpoint under `logs/rsl_rl/rhps1_velocity/<date>/` → read by the controller yaml's `policy_path`, no rebuild needed.
- Current C++ observation format (`utils.cpp`, case 0) is **V3, 126 dims**. The in-progress training run produces **566-dim V5** observations — the C++ side **cannot consume it yet**. Always check the ONNX metadata (`onnx.load`) before deploying a new checkpoint — a dims mismatch would silently misbehave otherwise, not just error out. See also [[rhps1-torque-calc-and-actuator-limits]] for the separate effort_limit sim-vs-real mismatch that also matters at deployment time.
- The mc_mujoco XML is deliberately **without `forcerange`** — an over-aggressive policy should blow up visibly in sim rather than being silently clipped. Never add it back.

## Other RHPS1-controller pitfalls already paid for (don't re-debug these)

- `MainRobot: RHPS1` module lists 42 joints, only 30 are actuated — `computeLimits` must iterate `jointNames`, not `refJointOrder`.
- `collisions: []` in config does **not** remove collision pairs from the module — RHPS1's leg pairs were blocking lateral stepping under QP because of this.
- The controller's q0 must match the training keyframe: since 2026-07-15 that's **KNEE_P 0.40** (was 0.622 before) — check this matches the real robot's halfsit before assuming a pose mismatch is a bug.
