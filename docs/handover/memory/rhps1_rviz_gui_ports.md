---
name: rhps1-rviz-gui-ports
description: "RViz-over-SSH topology for RHPS1 — resolved confusion between the mc_rtc ROS plugin (DDS) and the mc_rtc GUI (raw TCP), and which ports to forward for each"
metadata: 
  node_type: memory
  type: reference
  originSessionId: 130c6a30-210b-4529-b130-d55c89da01d8
  modified: 2026-08-06T06:37:04.272Z
---

Resolved 2026-08-06 (was previously thought to be an RViz config or ROS_DOMAIN_ID problem — it wasn't, it was port/channel confusion). Two entirely separate channels, easy to conflate:

- **mc_rtc's ROS plugin** publishes on `/control/<robot>/robot_description` (QoS `transient_local`), `/joint_states`, `/imu`, `/odom`, `/force/<sensor>`, and TF under the same prefix. This is what RViz actually consumes (`RobotModel` display pointed at the description topic, `Fixed Frame` set to the published TF root). This is DDS — governed by `ROS_DOMAIN_ID`.
- **The mc_rtc GUI is NOT DDS** — it's raw TCP on ports **4242 / 4343**. Unrelated to RViz. When SSH-tunneling for the GUI, forward these two ports specifically; RViz needs the DDS/`ROS_DOMAIN_ID` path instead, not a port forward.

## On the robot PC: launch RViz from the `~/workspace` tree, not `~/sanbox_leo`

`ros2 launch mc_rtc_ticker display.launch` works **only** with `~/workspace/install/setup_mc_rtc.sh` sourced (`mc_rtc_ticker` prefix = `~/workspace/devel/catkin_ws/install`). It is NOT available in `~/sanbox_leo`: that tree pins `mc_rtc_ros` at `7e130cb` (current upstream master), which restructured the repo so `mc_rtc_ticker`/`mc_rtc_rviz_panel` sit inside `src/mc_rtc_ros/` under a root metapackage `package.xml` — colcon stops at that package and never discovers them, so they are never built or installed. In that version `display.launch` also reverted to ROS 1 syntax; the ROS 2 one is `display.2.launch`. The `~/workspace` tree has the older `f4bc95f`, where `display.launch` IS the ROS 2 variant with an rviz2-format `display.rviz`.

**Do not rebuild anything to "fix" this** — use two terminals, one per tree:
- Terminal A: `source ~/sanbox_leo/workspace/install/setup_mc_rtc.sh` → `mc_mujoco` / the controller
- Terminal B: `source ~/workspace/install/setup_mc_rtc.sh` → `ros2 launch mc_rtc_ticker display.launch`

They interoperate because DDS discovery is independent of install prefix, and both trees export `ROS_LOCALHOST_ONLY=1` with `ROS_DOMAIN_ID` unset (0) on both sides. Never source both setup scripts in one shell (`LD_LIBRARY_PATH`/`AMENT_PREFIX_PATH` clash). Caveat: the rviz panel from `~/workspace` talks to the `sanbox_leo` controller over the mc_rtc GUI IPC socket — protocol, not ABI, so normally fine; suspect it first if the panel misbehaves.

**Why:** Léo pushed back on being told to rebuild for something that already worked, and was right — the symptom was just the wrong terminal's environment.
