# Crazyflie 2.1 CTBR Real-Flight Guide (`our-IPC`)

This manual covers end-to-end physical flight with **Crazyflie 2.1 Brushless + Nokov Mocap + Crazyswarm + `our-IPC` (CTBR)**. All flight launchers, configs, scripts, and the patched v27 runtime live inside `our_ipc_cf2_support/`.

---

## 1. Hardware & Network Baseline

| Component | Setting |
|---|---|
| Vehicle | Crazyflie 2.1 Brushless, `radio://0/80/2M/E7E7E7E702` (`id: 2`, `channel: 80`) |
| Crazyradio USB | Verified stable on USB port `3-7` (if ACK loss spikes, replug/move back to `1-7`) |
| Nokov Mocap | Server `10.1.1.198`, rigid body `cf2` (check asset ID with `nokov_id_probe.sh`) |
| Flight Volume | Geofence `[-3.0, -3.0, 0.20]` → `[3.0, 3.0, 2.50]` m |
| Validated Thrust Workpoint | `hover_perc = 0.3979` (re-measure per battery pack / hardware swap) |
| Validated Attitude Align `C` | `mocap.body_align_rpy_deg = [-0.1219985541, -1.6401630596, -2.2967054965]` |

### Rigid-Body Asset ID Sync (3 Places)
Nokov asset IDs can renumber whenever a rigid body is deleted/recreated. Always keep these 3 files identical:
1. `our_ipc_cf2_support/config/nokov_cf2_pose_only.yaml`
2. `/home/nan/planning/nokov_mocap_ws/src/mocap_nokov/config/mocap.yaml`
3. `/home/nan/planning/ego-planner/src/ego_crazyswarm_bridge/config/nokov_cf2_pose_only.yaml`

---

## 2. Environment Setup (Every Terminal)

> **CRITICAL**: Always source `IPC_ws/devel/setup.bash --extend` **last** so `quadrotor_msgs/PositionCommand` MD5 resolves to `our-IPC`'s `uav_sim/quadrotor_msgs` instead of `ego-planner`.

```bash
source /home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/scripts/env.sh
```

To verify:
```bash
rospack find our_ipc our_ipc_cf2_support quadrotor_msgs
rosmsg md5 quadrotor_msgs/PositionCommand
```

### Building the Catkin Workspace
When running `catkin_make`, open a **clean** shell and source **only** `/opt/ros/noetic/setup.bash` first (do NOT source `ego-planner` before compiling, otherwise `quadrotor_msgs` can be shadowed):

```bash
source /opt/ros/noetic/setup.bash
cd /home/nan/planning/IPC_ws
catkin_make -j$(nproc)
```

---

## 3. Build the Patched CTBR Real-Flight Runtime

Run once after cloning/moving the repo (or whenever `ctbr_runtime/src/` changes):

```bash
source /home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/scripts/env.sh
bash $(rospack find our_ipc_cf2_support)/ctbr_runtime/build_ctbr_runtime.sh
```

This builds into `our_ipc_cf2_support/ctbr_runtime/build/` (gitignored) and automatically verifies:
- **Nokov-only `liblibmotioncapture.so`** (zero NatNet dependency — fixes exit `SIGSEGV -11`),
- **`libctbr_entry_transport.so` (v27)** (`capacity: 65536`, `MOCAP_QUARANTINE_RESYNC`, no `mocap_quarantined` early return),
- **Patched `crazyswarm_server` (v23–v27)** (`$ORIGIN` RPATH, zero `src/IPC` paths, `LATE_PACKET_FAILURE_TOLERATED`, `TRANSPORT_UNCERTAIN_OBSERVED`, `MOCAP_STALE_TOLERATED`, 300 ms mocap window, 400 ms transport grace, 15 consecutive failure limit).

---

## 4. Pre-Flight Checklist (Prop-Off First)

1. **Power-cycle CF2**, close `cfclient` (only one radio client allowed), verify Crazyradio on USB `3-7`.
2. **Verify Nokov tracking & asset IDs**:
   ```bash
   bash $(rospack find our_ipc_cf2_support)/scripts/nokov_id_probe.sh 10.1.1.198
   ```
   Confirm `cf2` and active obstacle rigid bodies are tracked.
3. **Check static/real obstacle geometry offline** (before flying a new layout):
   ```bash
   rosrun our_ipc_cf2_support check_obstacle_layout.py \
     --hover -1.62 -0.63 --goal 2.60 -0.55 \
     --box 1.30 -0.60 0.6 0.6 --inflation 0.18
   ```
4. **Prop-off shadow ground check** (NO ARM, NO obstacles):
   ```bash
   roslaunch our_ipc_cf2_support cf2_ground_check.launch
   ```
   In a second terminal:
   ```bash
   rosrun our_ipc_cf2_support rc_mode_switch.py manual
   ```
   In a third terminal:
   ```bash
   rosrun our_ipc_cf2_support task_f0_ground_check.py --duration 10
   ```
   Confirm all checks pass (`mocap_odom`, `our_ipc_node`, `ego_crazyswarm_bridge`, `task_hover_observer`, `/our_ipc/bodyrate_safety` wired).
5. **Obstacles mode**:
   - **5 real Nokov-tracked boxes** (`obstacle1`, `obstacle2_2`, `obstacle3_1`, `obstacle3_2`, `obstacle3_3`; `obstacle2_1` disabled): pass `obstacles:=mocap`.
   - **Virtual static boxes** (`config/virtual_obstacle_cf2.yaml`): pass `obstacles:=static` (only if updated to match physical room — never mix `mocap` and `static`!).
   - **Open room**: pass `obstacles:=none`.

---

## 5. Live Flight Procedure

### Terminal A — Launch Full Flight Stack
Validated one-command flight entry (auto-creates `CTBR_ENTRY_TRACE_FILE` under `~/.ros/our_ipc_logs/entry_traces/` if unset, and launches `gate_session.py` to record `~/gate_sessions/<timestamp>/flight.bag` + `runtime_params.yaml`):

```bash
source /home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/scripts/env.sh
roslaunch our_ipc_cf2_support cf2_paper_flight.launch arm:=true obstacles:=mocap
```

- **SFC cache ablation (baseline, cache OFF)**: append `cache:=false`.
- **Exploratory / no-deadline flight**: use `cf2_gate_interactive.launch` (defaults `tracking_seconds:=36000 airborne_seconds:=36000`), or override on `cf2_paper_flight.launch`.
- **Runtime overrides** (applied after YAML load, before nodes start): `path_dis:=0.07`, `vx_max:=0.8`, `ax_max:=1.0`, `expand_fix:=0.18`, `expand_dyn:=0.18`, `planar:=false`, `target_z:=0.60`, `hold_radius:=0.35`, `constraint_slack:=1.5`, `takeover_wait_timeout:=60`, `solver_debug:=true`.

### Terminal B — RC Mode Switch (Start in `manual`)
```bash
source /home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/scripts/env.sh
rosrun our_ipc_cf2_support rc_mode_switch.py interactive
```

### Terminal C — Takeoff, Takeover, Goal, and Land
```bash
source /home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/scripts/env.sh

# 1) High-level takeoff to 0.60 m (controller=1)
rosservice call /cf2/takeoff "groupMask: 0
height: 0.60
duration: {secs: 3, nsecs: 0}"

# 2) Once hovering steadily, arm bridge takeover window
rosservice call /ego_crazyswarm_bridge/prepare_takeover "{}"

# 3) In Terminal B, type: command
#    Wait until bridge reports TRACKING and entry_status reports CTBR_SOURCE_OBSERVED.

# 4) Send a goal: either click "2D Nav Goal" in RViz (via rviz_goal_bridge.py), OR run:
rosrun our_ipc_cf2_support checked_frontend_goal.py --dx 2.0 --dy 0.0 --max-horizontal 4.6 --wait 10 --execute

# 5) Manual land at any time
rosservice call /ego_crazyswarm_bridge/land "{}"
```

### Useful Runtime Verification Commands
```bash
rosparam get /our_ipc_node/hover_perc
rosparam get /our_ipc_node/mocap/body_align_rpy_deg
rosparam get /our_ipc_node/sfc_cache/enabled
rosparam get /ego_crazyswarm_bridge/hold_thrust
rostopic echo /ego_crazyswarm_bridge/state
rostopic echo -n1 /cf2/bodyrate_entry_status
```

---

## 6. Coupled Parameter Inequalities (Check Before Changing Speed/Limits)

All three inequalities must hold simultaneously, otherwise MPC/bridge/HOLD will reject trajectories and trigger guarded `Land`:

1. **Reference cruise speed** (decided by `path_dis`, NOT `v_max`):
   $$v_{\text{ref}} = \frac{\text{ref\_dis} \times \text{path\_dis}}{\text{mpc.step}} = \frac{1 \times 0.07}{0.1} = 0.70\ \text{m/s}$$
2. **Bridge norm bounds vs QP slack** (`constraint_slack = 1.5`, `planning_acceleration_margin = 0.12`):
   $$\text{slack}\cdot\|v_{\max}\|_2 \le \text{bridge.maximum\_velocity}\quad (1.5 \times \sqrt{0.8^2+0.8^2+0.45^2} = 1.825 \le 2.10)$$
   $$\text{slack}\cdot\|a_{\max}\|_2 - \text{margin} \le \text{bridge.maximum\_acceleration}\quad (\le 2.40)$$
3. **Hold-recovery braking feasibility**:
   $$\frac{v_{\text{ref}}^2}{2\,a_{\max}} \le \text{hold\_radius}$$
   With `u_max = 2.0`, `hold_radius = 0.35`, offline probe shows critical speed $\approx 0.76\ \text{m/s}$, so `0.70 m/s` (`path_dis = 0.07`) stays safely inside recovery bounds.
4. **Deadline guard coupling**:
   `airborne_seconds` starts at `z >= 0.40 m`; `tracking_seconds` starts at first `TRACKING`. Because `takeover_wait_timeout = 60 s`, `airborne_seconds` is set to `120 s` (`3 + 8 + 60 + 17 + 5 = 93 s` worst-case, `27 s` margin).

---

## 7. Safety Rules & Emergency Recovery

- **Keep Terminal A untouched** until landed (`Ctrl-C` kills `deadman_pub` + `bridge` → `HOLDING` → automatic `Land`).
- **`cf_arm_mocap_wrapper.sh`** always sends `--disarm` on exit via `EXIT` trap whenever `arm:=true`.
- **Emergency land**: `rosservice call /ego_crazyswarm_bridge/land "{}"` (or `rosservice call /cf2/land "groupMask: 0, height: 0.05, duration: {secs: 2, nsecs: 500000000}"`).
- **USB radio wedged / repeated ACK failures**: unplug Crazyradio, wait 3 s, replug into USB `3-7` (or `1-7`), power-cycle CF2, relaunch.
- **Post-flight inspection**:
  ```bash
  rosrun our_ipc_cf2_support analyze_flight_bag.py ~/gate_sessions/<session>/flight.bag
  rosrun our_ipc_cf2_support analyze_cf2_landing_bag.py ~/gate_sessions/<session>/flight.bag
  ```

See also:
- [CALIBRATION_GUIDE.md](CALIBRATION_GUIDE.md) — attitude alignment `C` & hover thrust calibration
- [KEY_ISSUES_AND_SOLUTIONS.md](KEY_ISSUES_AND_SOLUTIONS.md) — all critical bugs encountered and verified fixes
