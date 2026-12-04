---
name: rhps1-pc-state-snapshot
description: "Snapshot of the RHPS1 robot PC's runtime/process state as of 2026-07-31 evening — stale processes on ports 2809/2810, EtherCAT NIC PCI address mismatch, PPC screen-reading deploy-key blocker. Time-sensitive, re-verify before acting."
metadata: 
  node_type: memory
  type: project
  originSessionId: 130c6a30-210b-4529-b130-d55c89da01d8
  modified: 2026-08-06T05:39:08.934Z
---

**This is a frozen snapshot from a 2026-08-06 handover note describing the robot PC's state as of 2026-07-31 evening — not necessarily still true.** Re-check current process/port state before acting on any of this. None of the items below were build problems.

## Stale processes holding ports 2809/2810

`omniNames`, `rtcd2`, and two `sudo -E ./hrpsys_mc_rtc.sh` processes from an **old** build tree were still running. While they run, `nocnoid.py` attaches to that stale RTCManager instead of a fresh one — a second, independent reason `CylinderToAngle` wasn't loading (the other being the EtherCAT NIC issue below). `clear-omninames.sh` (shipped with `hrpcnoid_rhps1`) also cleans `/var/lib/omniorb/omninames*.bak`.

**Per [[rhps1-working-rules]]: ask before killing any of these** — do not act on this unilaterally even if a fresh check confirms they're still running.

## EtherCAT NIC / PCI address mismatch

`r_prepare_ecm.sh` detaches PCI address `0000:00:19.0`, but this machine's actual EtherCAT NIC is `00:1f.6 Intel Ethernet Connection (6) I219-V` — hence `echo: write error: No such device`. `ip link` only shows `lo` and wifi, so the NIC is already detached (expected state for EtherCAT use). `atemsys` is loaded and `/dev/atemsys` exists.

**Confirm with Léo's colleague before changing the PCI address in the script** — detaching the wrong one cuts the machine's network.

## omniORB nshost drift (not a durable fix yet)

`/etc/omniORB.cfg` and the installed `nocnoid.py` both say `localhost`, but any edit to the **installed** `nocnoid.py` is lost on the next `hrpcnoid_rhps1` build, because `rtm.nshost = "rhps1c"` is hardcoded upstream at `scripts/nocnoid.py:26`. Durable fix (not done): fork `hrpcnoid_rhps1` under `leonassim` and re-pin to it.

## PPC screen reading — deploy key blocked

The PPC's screen is only accessible via photo, hence `scripts/ppc/diag.sh` (read-only, gathers everything at once) and `scripts/ppc/report.sh` (pushes the capture to a `ppc-reports` branch via git plumbing — `hash-object`/`mktree`/`commit-tree` — specifically to avoid touching the index, worktree, or HEAD).

**Push doesn't work yet**: the PPC's SSH key isn't Léo's and has no write access. Fix (not done): a per-repo deploy key with write access, plus `git config core.sshCommand "ssh -i <key> -o IdentitiesOnly=yes"` scoped to that clone — a deploy key avoids putting Léo's GitHub account on that machine, which was the actual blocker.
