---
name: rhps1-working-rules
description: Non-negotiable safety/collaboration rules for working on the RHPS1 real robot and its controller code — read before any hardware-adjacent action
metadata: 
  node_type: memory
  type: feedback
  originSessionId: 130c6a30-210b-4529-b130-d55c89da01d8
  modified: 2026-08-07T05:03:09.940Z
---

Rules stated as non-negotiable by Léo (handover note, 2026-08-06, written on the dev PC `~/mc-rtc-superbuild` branch `real-robot-safe` about work on the robot PC):

- **Real hardware — no abrupt action.** Nothing that moves the robot without Léo's explicit approval.
- **Never kill a process without explicit agreement.** A request to "check"/"verify" something means read-only, full stop — do not `kill`/`pkill` anything encountered while investigating, even stale-looking processes (see [[rhps1-pc-state-snapshot]] for a concrete case: stale `omniNames`/`rtcd2`/`hrpsys_mc_rtc.sh` processes holding ports 2809/2810 — flagged as needing cleanup, but explicitly "ask before killing").
- **Never `Co-Authored-By: Claude` in commits** on this project.
- **Commit as `lmoussafir <leonassim@hotmail.fr>`, and write commit messages in English.** Stated 2026-08-07. The trap: the robot PC's *global* git identity is `ThomasDuvinage <t.duvinage@outlook.fr>`, so any commit made without an override is attributed to him. Set it per repository, never globally — the machine is shared and the global identity is legitimately Thomas's:
  ```
  git -C <repo> config user.name "lmoussafir"
  git -C <repo> config user.email "leonassim@hotmail.fr"
  ```
  Already set on `~/sanbox_leo/mc-rtc-superbuild` and `~/sanbox_leo/workspace/devel/rl_controller`. Do it on any new clone before the first commit. 16 commits from 2026-08-06/07 carry the wrong author; Léo decided **not** to rewrite them, because the superbuild pins rl_controller by SHA and a force-push would break those pins and every other clone.
- **Never push to any repository other than Léo's own (`Leonassim/...`).** Stated 2026-08-06. This holds even when the machine's credentials happen to grant write access — the robot PC's key is ThomasDuvinage's and has admin on shared lab repos such as `isri-aist/hrp5p-iob`, `isri-aist/RHPS1`, `isri-aist/mc_rhps1`, `ThomasDuvinage/hrpcnoid_rhps1`. Commit locally and hand the decision to Léo; having the right is not having the mandate.
- **The robot is position-controlled**: `kp` gains cannot be lowered to soften anything on the hardware side — that lever doesn't exist here.
- **README/commit prose**: brief, command-oriented, no over-explanation.

**Why:** stated explicitly as safety rules for real-hardware work, not stylistic preferences — treat as hard constraints, not defaults to weigh against convenience.

**How to apply:** before running any command that stops/restarts a process, touches EtherCAT config, changes gains, or moves the robot on this project (RHPS1, `hrp5p-iob`, `mc-rtc-superbuild`, `rl_controller`), stop and ask first — regardless of how confident the diagnosis is. This applies on any machine used for this project (dev PC, robot PC, or others), not just the one the rule was written on.
