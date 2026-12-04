---
name: rhps1-torque-debug
description: RHPS1 robot bodystat shows torque=0.000 on all joints despite correct voltage/normal operation — investigation in progress on a different PC
metadata: 
  node_type: memory
  type: project
  originSessionId: 130c6a30-210b-4529-b130-d55c89da01d8
  modified: 2026-08-06T13:31:33.306Z
---

Goal: display live real torque/current for RHPS1 robot joints (at minimum L_KNEE_P / R_KNEE_P) for monitoring/verification purposes.

**Status as of 2026-08-06 (updated same day, later in session)**: initial assumption that this new session's machine had nothing was WRONG — after a deeper look, this machine (`/home/rhps1user`) turns out to be a full RHPS1 dev/robot machine: `hrp5p-iob` checked out at `~/workspace/devel/hrp5p-iob` (and a duplicate at `~/sanbox_leo/workspace/devel/hrp5p-iob`, same branch/commit), `bodystat`/`elmostat`/`io_main`/`alloc_iob` already built at `~/workspace/install/bin/`, acontis EC-Master SDK at `/opt/EC-Master-Linux`, and historical `io_main` logs at `/var/log/io_main.log.*`. Do not assume "wrong machine, nothing to do here" again for this project — check `~/workspace/devel/hrp5p-iob` first.

**Why:** the user has multiple machines set up for RHPS1 work (this one, "the other PC", and a `~/sanbox_leo/` workspace) — presence of the repo must be checked per-machine, not assumed.

**How to apply:** on any machine, run `find ~ -maxdepth 4 -iname "*hrp5p-iob*"` (or check `~/workspace/devel/hrp5p-iob`) before concluding the repo isn't present.

## Major correction to the original hypothesis (found 2026-08-06)

The repo on **this** machine is checked out at `~/workspace/devel/hrp5p-iob`, branch `topic/EC-master3.2-rhps1` (commit `a28a148`, "fix: init perf measurement before ecmasterinit") — NOT the `RHPS1` branch the original investigation referenced. This branch is an active migration to acontis EC-Master 3.2 (recent commit history: "first migration commit", "fix migration to match EC-Master 3.2", "switch to IntelGbe link layer"). Confirmed via `ldd ~/workspace/install/bin/io_main` → linked against `libBodySignalLib.so.1`, **not** `SoemBodySignalLib` — meaning the real runtime code path is `BodySignalLib/src/DeviceMotorImpl.cpp`, not the Soem variant the original investigation examined (`iob/CMakeLists.txt` only picks `SoemBodySignalLib` when `ETHERCAT_MASTER STREQUAL "SOEM-master"`; default/unset → `BodySignalLib`, the acontis one).

In `BodySignalLib/src/DeviceMotorImpl.cpp`: `ratedCurrent_` (float member) has no default initializer in the header and is not set in the constructor init list — only `MotorInit()` sets it via `GET_SDO<float>(ratedCurrent_, 0x303F, 1, ...)`. `GetCurrent()`/`GetTorque()` both scale the raw PDO value by `ratedCurrent_`.

**But**: this same `ratedCurrent_` (via `dev->GetRatedCurrent()`) is what `TransListenerImpl.cpp` uses to compute `param.ratedTorque` (`iob/TransListenerImpl.cpp:449`), and `bodystat.cpp` explicitly **skips printing a joint's row entirely** if `ratedTorque==0` (`if (!iob_mem->param[i].ratedTorque) continue;`, `bodystat.cpp` around line ~200). Since the user reports rows ARE visible with `torque=0.000` (joints not missing from the table), `ratedCurrent_` is almost certainly NOT zero. **The original "ratedCurrent_ reads back as 0" hypothesis looks wrong** — it would have hidden the joint rows instead of showing 0.000.

**Revised leading hypothesis**: the raw PDO fields feeding the calculation (`procDataIn_.Torque_RData_` / `Current_RData_`, populated in `DeviceMotorImpl::ReadProcData()` from `EC_GETBITS` at `Torque_RInfo_`/`Current_RInfo_`) are the ones stuck at 0, while `ratedCurrent_` (a one-time SDO-read constant, independent of the cyclic PDO) is fine. This would explain the full symptom set: torque/current always 0, but voltage (186V, read via a separate SDO 0x6079) and position/control (separate PDO fields) work normally, and joint rows still render because `ratedTorque` (computed once from the SDO constant) is nonzero.

Not yet confirmed — needs either (a) reading the RHPS120230105.xml ENI's actual PDO entry order for a drive like LKneeP to check whether the hardcoded `"%s.Inputs_3.Torque actual value"` / `"%s.Inputs_6.Current actual value"` name/index still matches post EC-Master-3.2-migration, or (b) running `elmostat` live next time the robot/EtherCAT bus is actually up on this machine (`io_main`/`alloc_iob` are NOT currently running here as of 2026-08-06 — checked via `ps aux`, no process; also found stale shm segments in `ipcs -m` marked "dest" with nattch=2, i.e. leftover from a past run that didn't shut down cleanly).

Log check on this machine (`/var/log/io_main.log.*`, several sessions June–July 2026): no `"Torque actual value not found"`, no `"Current actual value not found"`, no `"Cannot Get DictionaryData(CL[1]..."` anywhere — consistent with the other PC's findings, PDO name lookup succeeds. One large log (`io_main.log.20260730192141`) shows `LKneeP`/`RKneeP` stuck in EtherCAT `<INIT>` state instead of reaching `<OP>` — but that looks like a separate failed bus-init session, not the "robot works fine but torque=0" scenario, so probably not the relevant log for this bug.

## Architecture (3 GitHub repos, cloned on the *other* PC)

- **isri-aist/hrp5p-iob** (branch `RHPS1`) — real/complete IOB shared-memory layer.
  - `iob/iob.cpp`: C API `open_iob()` / `read_actual_torques()` / `read_power()`
  - `iob/TransListenerImpl.cpp`: computes `state.torque[id] = gearRatio*torqueConst*current` each cycle from real EtherCAT current
  - `BodySignalLib/SoemBodySignalLib/src/DeviceMotorImpl.cpp`: reads raw EtherCAT PDOs "Current actual value"/"Torque actual value" (0x6078/0x6077), scaled by motor nominal current read via SDO 0x303F
  - `iob/bodystat.cpp`: ready-made per-joint dashboard (angle, torque Nm + %nominal, temp, gains) — already compiled and running on the other PC
  - `iob/elmostat.cpp`: ready-made per-drive RAW values (pre-calculation) — not yet compiled/run, planned next step
- **fkanehiro/hrpsys-base** (branch `ubuntu2204+rtm2`) — generic OpenHRP framework. Defines standard `iob.h` API + OpenRTM `RobotHardware` component that republishes torque on `m_tauOut` port.
- **isri-aist/hrpsys-rhps1** (branch `openrtm2`) — RHPS1-specific RTC components: `AngleToCylinder`/`CylinderToAngle` (hip/ankle linear-cylinder mechanism) + `khi_cylinder_table.h` (precomputed length↔angle table from `*_table.dat` files). Separate topic, unrelated to torque/current — relevant only if linear joints (hip R/P, ankle R/P) come up again.

## Real startup chain (RHPS1init.in, on the other PC)

`io_main` (proprietary acontis EC-Master binary, `/opt/EC-Master-Linux/Bin/Linux/x64/`, **NOT** SOEM) + `alloc_iob`, launched with config `RHPS1.conf` referencing ENI file `eni/RHPS120230105.xml`. `RHPS1.conf` lists 30 ELMO drives with IDs (e.g. `L_KNEE_P`=id 3, `R_KNEE_P`=id 11).

ENI verified: PDOs "Current actual value" (0x6078) and "Torque actual value" (0x6077) ARE active in SM3 assignment for each drive — not a theoretical EtherCAT mapping problem.

## Bug

`bodystat` (already compiled, running) shows `torque=0.000` for ALL joints, ALL the time — while voltage reads correctly (186V) and the robot operates normally (position/control OK) for a long time.

## Ruled out (checked in `/var/log/io_main.log`, other PC)

- No `"Current actual value not found."` / `"Torque actual value not found."` → PDO found/linked at startup
- No `"Cannot Get DictionaryData(CL[1] \"Motor Rated Current\")"` → SDO read of nominal current doesn't error out
- Confirmed correct ENI actually loaded (`RHPS120230105.xml`, via io_main command line)

## Background noise (probably unrelated, keep in mind)

Real-time jitter warnings (~630µs) and WKC errors (act/set=30/90) + EtherCAT frame loss — robot works normally despite this, so likely tolerated/not the root cause.

## ✅ SOLVED 2026-08-06 on live hardware — 0x6078 is dead, 0x6077 works

Measured with robot powered and **servo ON** (`STAT=0x12b7` → `sw&0x6f==0x27` Operation Enabled, `CTRL=000f`):

| drive | `elmostat` TORQUE (raw 0x6077) | `bodystat` torque (via 0x6078) |
|---|---|---|
| LCrotchY | `ffe3` = −29 | 0.000 |
| LKneeP | `0056` = +86 | 0.000 |
| RKneeP | `004b` = +75 | 0.000 |
| LCrotchPRI | `009b` = +155 | 0.000 |

Signed, left/right-symmetric, physically plausible → real data. **0x6077 (Torque actual value) is fully populated; 0x6078 (Current actual value) reads 0.** Since `state.torque = gearRatio*torqueConst*GetCurrent()` and `GetCurrent()` reads only `Current_RData_` (0x6078), the whole chain collapses to zero.

**Critical: always check `SRV` first.** With servo OFF the drives command no current, so `torque=0.000` AND raw `TORQUE=0000` are both *expected* and prove nothing. An earlier servo-OFF snapshot looked identical to the bug. Baseline taken servo-OFF also showed `AD0` (PDO 0x1a1d) non-zero while `TORQUE` (0x1a13) and `AUXANGLE` (0x1a1e) were zero — since 0x1a1d sits *between* them in SM3 order, that already ruled out "tail of the PDO block truncated".

### What the number actually is: CURRENT in amps, not N·m

The VRML model (`RHPS1main.wrl`) is where `alloc_iob.cpp:230-231` reads `gearRatio` and `torqueConst`. **All 62 joints have `gearRatio 1`, and `torqueConst` appears only once — in the PROTO declaration, default `1`.** No joint overrides either. Knee `climit` is `108`, explicitly commented `## for simulation`. These are placeholders; the real actuator values (N=210, Kt=0.101, Cl=1.01A — see [[rhps1-torque-calc-and-actuator-limits]]) are nowhere in the model.

So `state.torque = 1 × 1 × GetTorque() = ratedCurrent × Torque_RData_/1000`, i.e. **motor current in amps**. bodystat's "torque" column has always been a current, before and after the fix — the fix only changed which PDO feeds it.

Using 0x6077 as a current source is **exact, not an approximation**: 0x6077 is per-thousand of rated *torque*, 0x6078 per-thousand of rated *current*, and for a PMSM in the linear region `T/T_rated = (I·Kt)/(I_rated·Kt) = I/I_rated` — the two per-thousand figures are identical.

Conversion for the knees (direct drive): `τ_knee [N·m] = I [A] × N × Kt = I × 210 × 0.101 = I × 21.21`. A bodystat reading of 1.84 → ≈39 N·m, consistent with the 23–41 N·m hand calculation. This finally unblocks the backdrivability measurement, which needed current.

**Do not "fix" this by putting 210/0.101 into the VRML.** `gearRatio` is also used for `speed = GetSpeed()/gearRatio` (`TransListenerImpl.cpp:53`) and, critically, on the **command** path: `tau = command.torque[id]/gearRatio/motors.size()` (line 323). Changing it would alter commanded motor torque on a position-controlled robot. Convert downstream instead.

For the cylinder-driven joints (hip P/R, ankle P/R) the lever arm varies with angle, so joint torque is not `constant × current`; `CylinderToAngle` does that conversion (its `tau` output port exists but is connected to nothing in `nocnoid.py`).

### The fix — APPLIED and built 2026-08-06, commit `b99f308` (not pushed)

Committed on `hrp5p-iob` branch `topic/EC-master3.2-rhps1` as "read joint torque from 0x6077 instead of 0x6078", built and installed into `~/sanbox_leo/workspace/install`. **Not pushed** — `isri-aist/hrp5p-iob` is a shared lab repo (the robot PC's key does have push rights, admin:true, but that's a decision for Léo).

Activation needs no manual process kill: `RHPS1init` already does `killall -9 io_main` before relaunching, so the next `sudo RHPS1init` picks up the new binary. Verification is pending robot power (io_main needs the EtherCAT bus): `bodystat` should show non-zero torque, and the `(%)` column equals `Torque_RData_/1000`.

Impact check done before building — measured torque is **not** used for control:
- `rr.jointTorque()` in `NewRLQPController.cpp:497-500` only logs `[limits] tau upper/lower` warnings (alongside position/velocity ones). Expect those warnings to start appearing, where a zero torque made them impossible — that's a gain, not a regression. Léo confirmed the controller doesn't use it.
- The policy observation does not include torque (`utils.cpp`).
- `nocnoid.py` connects `rh.tau` → `cta.tauIn` (CylinderToAngle) and → `mc.taucIn` (`MCControl.cpp:596` → `setJointTorques`), but CylinderToAngle's own `tau` **output** is connected to nothing.

Note `iob/config.h` is a tracked-but-generated file holding the local `IOB_SHARE_DIR` path — always shows as modified, never commit it.

### The fix, as originally derived

In `iob/TransListenerImpl.cpp:61`, switch from `GetCurrent()` to `GetTorque()` — **but do not keep `torqueConst` in the product**. `GetTorque()` already includes `torqueConstant_`, which `io_main.cpp:227` sets from `iob->param[jointId].torqueConst`:

```cpp
double GetTorque() { return sgnTorque_*(ratedCurrent_*torqueConstant_)*Torque_RData_/1e3; }
```

So the correct line is `state.torque[id] = param.gearRatio * torque;` (sum of `GetTorque()` over drivers) — `gearRatio` **only**. Using `gearRatio*torqueConst*GetTorque()` would double-count `torqueConst`.

Applying it requires rebuilding hrp5p-iob and **restarting `io_main`**, i.e. dropping servo and releasing the robot — needs Léo's explicit go-ahead with the robot secured ([[rhps1-working-rules]]).

### Still open

`AUXANGLE` reads `00000000` on every drive in **both** servo-OFF and servo-ON states. Unlike torque this does not depend on servo, so it is a separate anomaly — either the aux-encoder PDO (0x20A0 via 0x1a1e) is also dead, or aux encoders aren't fitted/configured on this robot. Note `computeAuxAngles()` and `state.auxAngle` are used by bodystat's encoder-difference warning.

### Useful commands (read-only, need io_main running)

```
export LD_LIBRARY_PATH=~/sanbox_leo/workspace/install/lib:$LD_LIBRARY_PATH
cd ~/sanbox_leo/workspace/install/bin
timeout 3 ./bodystat  | sed 's/\x1b\[[0-9;]*[a-zA-Z]//g' | awk 'NF'
timeout 3 ./elmostat  | sed 's/\x1b\[[0-9;]*[a-zA-Z]//g' | awk 'NF'
```

---
## Static analysis (2026-08-06, before the hardware test) — how the target was narrowed

**PROVEN by elimination: `procDataIn_.Current_RData_` (raw PDO 0x6078) is 0.** Chain:
- `state.torque[id] = param.gearRatio * param.torqueConst * GetCurrent()` (`iob/TransListenerImpl.cpp:61`)
- `GetCurrent() = sgnTorque_ * Current_RData_ * ratedCurrent_ / 1e3` (`BodySignalLib/src/DeviceMotorImpl.cpp:157-161`)
- `param.ratedTorque = Σ gearRatio * torqueConst * GetRatedCurrent()` (`iob/TransListenerImpl.cpp:449`), where `GetRatedCurrent()` returns `ratedCurrent_`
- `bodystat.cpp` skips a joint's row entirely when `ratedTorque == 0` (`if (!iob_mem->param[i].ratedTorque) continue;`)

Since the knee rows ARE displayed, `ratedTorque != 0` ⟹ `gearRatio`, `torqueConst`, `ratedCurrent_` are all nonzero. The only remaining free variable in the torque product is `Current_RData_`. So it must be 0. **This definitively kills the earlier "ratedCurrent_ reads back as 0" hypothesis.**

`gearRatio`/`torqueConst` come from the VRML model via `iob/alloc_iob.cpp:230-231` (`getSFFloat`), not from `RHPS1.conf` (which only maps slaveId↔joint id — knee: `L_KNEE_P` id 3 ← `ELMO_LKneeP`/slave `LKneeP`, `R_KNEE_P` id 11 ← `RKneeP`).

## ENI fully verified CORRECT — ruled out as the cause

Checked `eni/RHPS120230105.xml` for `LKneeP` (PhysAddr 1003), `RKneeP`, `LCrotchY`:
- Variable names match the hardcoded C++ format strings **exactly**: ENI has `LKneeP.Inputs_3.Torque actual value` and `LKneeP.Inputs_6.Current actual value`, matching `MOTOR_INFO_NAME_R_TORQUE`/`_R_CURRENT`. (Also `Inputs_2.Velocity sensor actual value [counts/sec]` — which only matches the C++ string when `VEL_ACT_CNT` is defined; speed failure is non-fatal in code, side issue.)
- `0x1a1f` (contains 0x6078 Current) and `0x1a13` (contains 0x6077 Torque) are BOTH `Sm="3" Fixed="true"` and both listed in the `<Sm3>` Pdo assignment. SM3 order: 0x1a00, 0x1a0b, 0x1a0f, 0x1a13, 0x1a1d, 0x1a1e, **0x1a1f (Current, last)**.
- Offsets valid and in range: LKneeP inputs span [2312..2520) = 208 bits; `Recv` BitLength = 208 covers them fully. Current at [2504..2520), Torque at [2440..2456).
- **Trap I fell into — don't repeat**: in this ENI, `<Send>` (176 bits) = the OUTPUT span and `<Recv>` (208 bits) = the INPUT span. Comparing input variables against `Send` falsely suggests Current/AuxAngle fall outside the transferred range. They do not.
- Only InitCmds per drive are `0x6060` (Op mode = 8 = Cyclic Synchronous Position) and `0x60c2` (cycle time) — PDOs are `Fixed="true"` so no mapping SDO writes are needed/expected.

Conclusion: EtherCAT configuration is not the problem. The failure is at runtime — the drive isn't populating 0x6078, or the read of it isn't landing.

## IMPORTANT: elmostat CANNOT show the current — earlier plan was based on a false premise

`elmo_status` (`iob/memmap.h`, ~line 15-35) has fields `angle, auxAngle, speed, torque, status, din, ad, mode, command_angle, command_torque, control, dout, temperature, ad1` — **there is no `current` field**. `Current_RData_` is never copied into shared memory (grep confirms it appears only in `GetCurrent()` and `ReadProcData()`). So no existing tool can display the raw 0x6078 value without a code change.

What `elmostat` DOES show is `state.elmo[i].torque = in.Torque_RData_` (`iob/TransListenerImpl.cpp:166`) — that's **0x6077 Torque actual value, a DIFFERENT PDO** from the 0x6078 that feeds bodystat's torque. This makes elmostat a useful discriminator anyway, just not the one previously assumed.

## Promising practical path: 0x6077 is available but unused

`GetTorque()` (using `Torque_RData_`/0x6077) is fully wired — `SetTorqueConstant()` IS called at `iob/io_main.cpp:227` with `iob->param[jointId].torqueConst` — but `state.torque` uses `GetCurrent()` (0x6078) instead. If 0x6077 is populated while 0x6078 is not, then:
- `elmostat` already shows usable live per-drive torque today (hex, `unsigned short`, so negatives read as ff__), and
- a small change in `TransListenerImpl::motors2joints()` to use `GetTorque()` instead of `GetCurrent()` would make bodystat / RobotHardware `m_tauOut` / mc_rtc report real torque.

## Decisive tests — REQUIRE the robot powered + io_main running (was NOT running 2026-08-06)

1. `elmostat` → look at the TORQUE column for rows named `LKneeP` / `RKneeP`. Nonzero ⟹ 0x6077 works, problem is specific to 0x6078 ⟹ take the `GetTorque()` path above. Zero ⟹ broader input-image/EtherCAT problem.
2. `sdo` (already built at `~/workspace/install/bin/sdo`, read-only when called with 5 args / no value — 6 args means WRITE, don't). Usage: `sdo [slaveId] [type] [index] [subindex]`:
   - `sdo LKneeP short 0x6078 0` → read Current actual value straight from the drive
   - `sdo LKneeP short 0x6077 0` → read Torque actual value
   - `sdo LKneeP float 0x303F 1` → read Motor Rated Current (confirms `ratedCurrent_` empirically)
   This bypasses the PDO path entirely, so it separates "drive doesn't produce the value" from "PDO transfer/read is broken".

Note the tests interact with the live bus — per [[rhps1-working-rules]], get Léo's explicit go-ahead first even though they're reads.

Related: [[rhps1-architecture]], [[rhps1-torque-calc-and-actuator-limits]] (why the current is wanted — backdrivability question that can't be answered without it), [[rhps1-working-rules]] (read-only/no-kill rules apply here too)
