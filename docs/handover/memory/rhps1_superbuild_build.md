---
name: rhps1-superbuild-build
description: "mc-rtc-superbuild config decisions for RHPS1 (real-robot-safe branch) — pinned deps, config layering, and recurring CMake gotchas on this project"
metadata: 
  node_type: memory
  type: project
  originSessionId: 130c6a30-210b-4529-b130-d55c89da01d8
  modified: 2026-08-06T12:02:11.603Z
---

From a 2026-08-06 handover note, dev PC `~/mc-rtc-superbuild`, branch `real-robot-safe`, HEAD `e1f2791` at time of writing — re-verify branch/HEAD before trusting specifics below, but the gotchas are durable.

## Config layering (why this exists)

`etc/mc_rtc_superbuild.yaml` is installed to `${prefix}/etc` and exported via `MC_RTC_CONTROLLER_CONFIG` by `setup_mc_rtc.sh`, with **`LoadUserConfiguration: false`**. Purpose: neutralize a stale `~/.config/mc_rtc/mc_rtc.yaml` that was the actual reason the robot PC ran a different config than the dev PC. Layer order: `CONF_PATH` → `MC_RTC_CONTROLLER_CONFIG` → user config → `-f`.

## Hardware toggle

`WITH_RHPS1_HARDWARE=OFF` by default; governs `extensions/hardware/rhps1_lowlevel.cmake` → pulls in `drcutil-superbuild`, `isri-aist/RHPS1` (OpenHRP VRML model), `isri-aist/hrpsys-rhps1` branch **openrtm2** (the `CylinderToAngle`/`AngleToCylinder` RTCs), `ThomasDuvinage/hrpcnoid_rhps1` branch `ubuntu2204`.

## Pinned dependency, deliberately not on a branch tip

`mc_state_observation` pinned to `ArnaudDmt/mc_state_observation` @ `309a692d816ba2cec4de9df97b4b0c85331929a8` (pinned 2026-07-22, was `origin/addWaiko`). Bastien's fork is **53 commits ahead**, not behind — a comment in `mc_rtc.cmake` claiming it's behind is **wrong and not yet fixed**, don't trust it.

Everything is pinned from `b73adc1` / tag `working-rhps1-newrlqp-2026-07-22`, **on purpose**. **Do not put a `GIT_TAG` back on a floating branch** for these deps.

## Running mc_mujoco vs the real robot (same install, two configs)

`MainRobot: RHPS1` in `install/etc/mc_rtc_superbuild.yaml` is the **real-robot** entry point (module lists 42 joints in refJointOrder). mc_mujoco's model has 30, so running mc_mujoco against it dies with `Missmatch in model for rhps1, reference joint order has 42 joints but MuJoCo models has 30 joints`.

Léo already built the switch — do NOT hand-write an override yaml. `install/etc/mc_rtc_superbuild_mujoco.yaml` contains only `MainRobot: RHPS1_MuJoCo`; prepend it to `MC_RTC_CONTROLLER_CONFIG` (mc_rtc applies entries last-to-first, so first wins), everything else still comes from the base file so the two can't drift:

```
export UBUNTU_VERSION=noble
source ~/sanbox_leo/workspace/install/setup_mc_rtc.sh
MC_RTC_CONTROLLER_CONFIG=~/sanbox_leo/workspace/install/etc/mc_rtc_superbuild_mujoco.yaml:$MC_RTC_CONTROLLER_CONFIG mc_mujoco -s
```

Verified working 2026-08-06 (`NewRLQPController reset completed`). Notes from that run: `--without-visualization` makes it exit 1 on `mjv_cameraFrame: unknown camera type` — a headless artifact, not a controller fault, so smoke-test with that flag but read past it. `NO JOYPAD DETECTED` is expected without a gamepad and means the policy gets no velocity command. Policy still must be armed from the GUI ([[rhps1-rl-controller]]).

## Real-robot startup: the config-layering trap (hit 2026-08-06)

`hrpsys_mc_rtc.sh` does **not** export `MC_RTC_CONTROLLER_CONFIG` and does not source `setup_mc_rtc.sh`; neither does `.bashrc`. Launched from a fresh terminal, mc_rtc therefore never loads `install/etc/mc_rtc_superbuild.yaml` and silently falls back to `install/etc/mc_rtc.yaml` + the stale `~/.config/mc_rtc/mc_rtc.yaml` — exactly what `LoadUserConfiguration: false` was meant to prevent. Confirm in the log: it must say `Loading additional global configuration .../mc_rtc_superbuild.yaml`.

Consequence seen: `Enabled plugins: ROS (autoload)` only → **`mc_joystick_plugin` never loaded, so the gamepad does nothing** (the Sony pad on `/dev/input/js0` was fine). Correct launch:
```
source ~/sanbox_leo/workspace/install/setup_mc_rtc.sh
cd ~/sanbox_leo/workspace/install/share/hrpsys/samples/RHPS1
sudo -E ./hrpsys_mc_rtc.sh
```

**Before doing that, change `Timestep` to 0.005 in `mc_rtc_superbuild.yaml`.** It currently says `0.001` (right for mc_mujoco). The real robot's control loop is **200 Hz**: `RobotHardware.conf` has `exec_cxt.periodic.rate: 200` / `dt: 0.005`, while EtherCAT/io_main runs at 1 kHz (`RHPS1.conf: period 0.001`). `mc_openrtm` hard-checks the match and `error_and_throw`s on >1 µs difference (`MCControl.cpp:630`), so loading the superbuild config as-is would stop the controller from starting at all. The stale user config had `Timestep` commented out, which is why the robot ran (correctly, at 200 Hz).

Rate mismatch is also the leading hypothesis for the **vibration** Léo observed: in mc_mujoco the controller ticks at 1 kHz with `policy_step_size: 0.005` (policy every 5th tick); on the real robot it ticks at 200 Hz so the policy runs every tick, changing how PostureTask integration / finite differences / gains behave. See [[rhps1-rl-controller]].

## Pushing from the robot PC — SOLVED with a deploy key (2026-08-06)

`~/.ssh/id_ed25519` on the robot PC authenticates as **ThomasDuvinage**, who has only `pull` on `Leonassim/mc-rtc-superbuild` (verified: `gh api repos/leonassim/mc-rtc-superbuild --jq .permissions` → `"push": false`). `gh` is logged in as the same account, so it doesn't help either. Léo's own authorization can't change this — it's a GitHub ACL.

Fix in place: a dedicated write-enabled **deploy key** `~/.ssh/id_ed25519_superbuild`, scoped to that one clone so the default key is untouched everywhere else:
```
git -C ~/sanbox_leo/mc-rtc-superbuild config core.sshCommand \
  "ssh -i /home/rhps1user/.ssh/id_ed25519_superbuild -o IdentitiesOnly=yes"
```
Identity check returns `Hi Leonassim/mc-rtc-superbuild!` (deploy keys authenticate as the repo, not a user). Same recipe is the pending fix for the PPC, see [[rhps1-pc-state-snapshot]].

Minor: the remote URL is `git@github.com:leonassim/...` (lowercase) so every push prints `This repository moved. Please use the new location: .../Leonassim/...`. Harmless; fix with `git remote set-url origin git@github.com:Leonassim/mc-rtc-superbuild.git` if the noise is annoying.

Also: the dev PC and robot PC both work on `real-robot-safe` and diverge silently. On 2026-08-06 the same hrpsys-rhps1 fix existed on both (`e1f2791` remote vs a local duplicate) — always `git fetch` and compare before committing here.

## Recurring CMake pitfalls (each cost hours — check these first before deep-diving a build failure)

- `cmake --preset X` configures; `cmake --build --preset X` builds. `-D` flags passed to the **build** step are **silently ignored** — they must go on the configure step.
- Cloning a project is a **build** step (`clone-<name>` target), not configure — verify actual `WITH_...` flags with `grep WITH_... CMakeCache.txt`, don't assume from the clone step.
- A superbuild tree is **not relocatable** — absolute paths get baked into CMake caches. Don't move/copy an existing build tree expecting it to just work.
- A `-L` in a path (e.g. `sandbox-Leo`) gets swallowed as a linker flag — avoid `-L`-containing directory names for build/install prefixes on this project.
- `SUDO_CMD` is only set when the install prefix is **not** writable — if it is writable, drcutil's `${SUDO_CMD} sed -i` calls silently no-op, no error.
- `PKG_CONFIG_PATH` comes from the ambient environment — export `${prefix}/lib/pkgconfig` before the first build or pkg-config lookups fail unexpectedly.
- `hrpcnoid_rhps1` installs into `${HRPSYS_BASE_PREFIX}` / `${OPENHRP_DIR}`, resolved via **pkg-config**, not `CMAKE_INSTALL_PREFIX`. Check `pkg-config --variable=prefix hrpsys-base` and `openhrp3.1` agree before debugging an install-path mismatch.

## Two parallel superbuild trees on the robot PC (`rhps1c`) — don't confuse them

- `~/mc-rtc-superbuild` (branch `main`, HEAD `be391d0` 2026-07-08) → builds into `~/workspace`. The known-working reference tree. Gets the RHPS1 hardware layer from the **`extensions/rhps1-superbuild`** extension (repo `isri-aist/rhps1-superbuild`), which declares RHPS1, mc_rhps1, **hrpsys-rhps1**, hrpcnoid_rhps1.
- `~/sanbox_leo/mc-rtc-superbuild` (branch `real-robot-safe`) → builds into `~/sanbox_leo/workspace`. Léo's tree. Does NOT use `rhps1-superbuild`; it re-implements that layer in `extensions/hardware/rhps1_lowlevel.cmake` with pinned tags.

## Fixed 2026-08-06: missing `hrpsys-rhps1` in `rhps1_lowlevel.cmake`

Symptom: Léo's controller stack couldn't drive the real robot — `CylinderToAngle` wouldn't load. `WITH_RHPS1_HARDWARE` was already `ON` in the cache, so it was NOT a flag problem: the project was simply never declared, therefore never cloned.

Diagnosis method that nailed it fast: diff the installed `.so` names between the two trees (`ls install/lib/*.so | xargs -n1 basename | sort`, then `comm -23`). Exactly three were missing — `AngleToCylinder.so`, `CylinderToAngle.so`, `libkhiBaseStub.so` — and all three come from one `install(TARGETS ...)` rule in `hrpsys-rhps1/rtc/CMakeLists.txt:57`, i.e. one missing project explained all three.

Fix: added `AddProject(hrpsys-rhps1 GITHUB_PRIVATE isri-aist/hrpsys-rhps1 GIT_TAG c6f5d19c987073efcd17aff7d91f8029ed193ed4 SUBFOLDER openhrp DEPENDS openhrp3 hrpsys-base RHPS1 ${hrpsys_rhps1_CMAKE_ARGS})` to `extensions/hardware/rhps1_lowlevel.cmake`. Pin `c6f5d19` = the `origin/openrtm2` commit already running in the working tree, so it's known-good on this machine.

**`ROBOT` must be passed explicitly**: hrpsys-rhps1's CMakeLists does `FATAL_ERROR "Neither ROBOT nor ENV{ROBOT} are defined"`, and nothing (`.bashrc`, `setup_mc_rtc.sh`) exports `ROBOT`. Guard with `if(NOT DEFINED ENV{ROBOT}) set(hrpsys_rhps1_CMAKE_ARGS CMAKE_ARGS -DROBOT=RHPS1) endif()` — same pattern upstream `rhps1-superbuild` uses. Successful build prints `#warning USE SETTING / ROBOT == RHPS1`, a handy confirmation the arg landed.

Build recipe used (from `~/sanbox_leo/mc-rtc-superbuild`), targeting only the one project instead of rebuilding everything:
```
export UBUNTU_VERSION=noble          # the relwithdebinfo-noble preset's condition needs it, else configure is skipped
source ~/sanbox_leo/workspace/install/setup_mc_rtc.sh
cmake --preset relwithdebinfo-noble  # configure only; -D on --build is ignored
cd ~/sanbox_leo/workspace/build/superbuild
make clone-hrpsys-rhps1              # clone is a BUILD step, separate target
make hrpsys-rhps1                    # configure+build+install just this project
```
`share/hrpsys/samples/RHPS1/rtc.conf` has `manager.modules.load_path` pointing at `install/lib`, so `nocnoid.py`'s `ms.load("CylinderToAngle")` picks the new `.so` up with no further config.

Caveat carried over: `nocnoid.py` in that sample dir currently reads `rtm.nshost = "localhost"` (hand-edited). Rebuilding **hrpcnoid_rhps1** would revert it to the hardcoded `"rhps1c"` — see [[rhps1-pc-state-snapshot]]. Building `hrpsys-rhps1` alone does not touch it.

Related: [[rhps1-pc-state-snapshot]] for the robot PC's runtime state (stale processes, EtherCAT NIC) as of the same handover.
