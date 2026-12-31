# Key Issues Encountered & Verified Solutions

Consolidated engineering record of the 14 critical simulation and real-flight issues encountered during development of `our-IPC` (event-triggered SFC reuse + attitude feedback + CTBR + CF2.1 hardware stack) and their verified fixes.

---

## 1. A\* Terminal Grid Quantization Error
- **Symptom**: Aircraft consistently stopped `~3.29 cm` away from the exact commanded goal even in calm hover.
- **Root Cause**: `planner.cpp` only appended the exact continuous goal point when `add_goal_flag` was true (goal outside the local A\* window). For indoor goals inside the window, the terminal waypoint stayed snapped to the `0.1 m` A\* grid cell (max error `0.05 * sqrt(2) = 7.07 cm`).
- **Solution**: Removed the `add_goal_flag` gate in `our-IPC/src/planner.cpp` so the exact goal point is always appended whenever it is collision-free and reachable.
- **Result**: Terminal error dropped from **`3.29 cm` → `0.55 cm`**.

---

## 2. Mocap Body-to-Marker Tilt Bias (`C`), Hot-Glue Viscoelasticity & Nokov 360 s Silent Drop
- **Symptom**: Persistent `8.7–10.9 cm` hover and terminal position bias; ground calibration runs occasionally failed mid-way with zero ROS errors.
- **Root Cause**:
  1. `~2.1°` pitch/roll misalignment between the Nokov marker cluster and the CF2 IMU/body frame (`C = I` injected a constant lateral force `~0.078 m/deg`).
  2. Hot-glue marker mounts exhibited viscoelastic creep immediately after handling.
  3. On this Nokov SDK setup (`2.5.53.12`), `mocap_node` silently stopped publishing frames ~360 s after startup without exiting or printing to `/rosout`.
- **Solution**:
  - Calibrated and applied `mocap.body_align_rpy_deg: [-0.1219985541, -1.6401630596, -2.2967054965]` in `param_cf2_flight.yaml` (applied once in `planner.cpp` `OdomCallback`: `odom_q_ = (q_raw * C).normalized()`).
  - Enforced the **30–60 s hands-off settle rule** before static calibration segments.
  - Added `scripts/mocap_stream_watchdog.py` (audible/console alert on `>1 s` silence) and compressed 6-pose calibration to `<= 5 min`.
- **Result**: Hover/terminal bias dropped from **`8.7–10.9 cm` → `0.77–1.09 cm`**.

---

## 3. `crazyswarm_server` `SIGSEGV (-11)` on Exit (Nokov vs NatNet Symbol Collision)
- **Symptom**: `crazyswarm_server` crashed with exit code `-11` (`SIGSEGV`) during shutdown, corrupting or dropping end-of-flight diagnostics/traces.
- **Root Cause**: Upstream Crazyswarm's `liblibmotioncapture.so` links both **NatNet** and **Nokov** SDKs, which export 3 identical strong C++ symbols (`ClientCore` destructors and `GetServerDescription`). On exit, Nokov's destructor resolved into NatNet's implementation and segfaulted.
- **Solution**:
  - Added `ctbr_runtime/build_ctbr_runtime.sh` to compile a **Nokov-only `liblibmotioncapture.so`** (`LIBMOTIONCAPTURE_ENABLE_NOKOV=ON`, all other SDKs `OFF`) and link `crazyswarm_server` without `-lNatNet`.
  - Enabled `pre_vendor_trace_flush` in `crazyswarm_server` and the shutdown race guard in `ego_crazyswarm_bridge.py`.
  - Built-in `readelf -d` / `ldd` audit enforces zero NatNet linkage.
- **Result**: Clean process exit and intact exit-flushed entry traces.

---

## 4. Crazyradio USB Link & CTBR Scheduling Chain (v23 → v27)
- **Symptom**: Real flights intermittently latched `LANDING` on single radio packet drops, mocap quarantine deadlocks, or incomplete entry traces missing the failure tail.
- **Root Cause**: Host-side USB/radio scheduling jitter caused isolated NAK/timeout events far shorter than the Crazyflie firmware's `500 ms` watchdog; once quarantined, mocap updates starved; the original `8192`-event trace buffer filled before landing (`evidence_complete: false`).
- **Solution** (all consolidated in `our_ipc_cf2_support/ctbr_runtime/src/`):
  - **v23** (`LATE_PACKET_FAILURE_TOLERATED`): single late packet failure no longer immediately latches fault.
  - **v24** (`TRANSPORT_UNCERTAIN_OBSERVED`): `400 ms` transport uncertainty grace window.
  - **v25** (`MOCAP_QUARANTINE_RESYNC`): replaced the permanent `mocap_quarantined` early return with active resync so mocap uplink recovers instead of starving the Kalman filter.
  - **v26** (`MOCAP_STALE_TOLERATED`): relaxed thresholds aligned with firmware watchdog — mocap fresh window `300 ms`, transport grace `400 ms`, consecutive radio failure limit `15`.
  - **v27** (`"capacity":65536`): expanded entry-trace ring buffer from `8192` → `65536` events (~12.5 MB BSS) so full sortie + fault/landing tail are preserved (`dropped == 0`).
  - **Operational rule**: Crazyradio 2.0 verified on USB port `3-7`; if ACK loss spikes, replug/move back to `1-7`.

---

## 5. Transient Fault Latch Audit (`fault_sustain.h`)
- **Symptom**: Healthy flights aborted on single-tick noisy spikes (e.g., 1-frame mocap jump or 1 invalid derivative sample).
- **Root Cause**: Evidence-quality checks latched `TaskFault` on the very first bad cycle instead of distinguishing persistent failures from transient noise.
- **Solution**: Separated hard physical safety latches (Class A/B) from evidence-quality checks (Class C) using `our-IPC/include/fault_sustain.h` with `task_state/fault_sustain_s: 0.30` (30 ticks at 100 Hz; observed transient bursts are 1–7 ticks).
- **Result**: Eliminated nuisance single-tick aborts while preserving fast protection against real dropouts.

---

## 6. Velocity-to-Acceleration Estimation Window Bug (`velocity_window`)
- **Symptom**: `TaskVelocityAcceleration::valid` was false on **51–66%** of control cycles (up to 9–14 consecutive ticks), triggering recovery faults during takeover.
- **Root Cause**: `TaskVelocityAcceleration::add()` requires `>= 5` samples spanning `>= 0.65 * window`. At `100 Hz` mocap rate, the old `velocity_window: 0.04` only held **4 samples**, guaranteeing structural invalidation.
- **Solution**: Raised `task_state/velocity_window` from `0.04` → **`0.08`** (8 samples at 100 Hz, within `[0.02, 0.1]`).
- **Result**: Invalid rate dropped from **`55%` → `< 0.15%`** (worst observed burst well inside `fault_sustain_s = 0.30 s`).

---

## 7. Recovery Bounds Noise Trap & Three Coupled Speed/Accel/Hold Inequalities
- **Symptom**: MPC threw `"raw MPC state outside recovery bounds"` or `primal_infeasible` on entering `HOLD`, or the bridge rejected valid QP outputs and forced `LANDING`.
- **Root Cause**:
  1. `constraint_slack: 1.0` treated noisy double-differentiated mocap acceleration (e.g., `0.6202 m/s²` vs `0.6` limit) as a hard fault.
  2. `bridge` checks **Euclidean norm** while `param_cf2_flight.yaml` constrains **per-axis** bounds — previously `bridge` limits (`1.40 / 1.80`) were tighter than the QP feasible set.
  3. Reference cruise speed is `v_ref = ref_dis * path_dis / mpc.step`, NOT `mpc.vx_max`. With `path_dis: 0.09` (`0.90 m/s`), braking distance exceeded `hold_radius: 0.35` (critical speed `~0.76 m/s` at `u_max = 2.0`), causing immediate `HOLD` infeasibility.
- **Solution**:
  - Set `mpc/constraint_slack: 1.5` (widens recovery acceptance bounds without relaxing MPC's internal state bounds).
  - Aligned `cf2_bridge_live.yaml`: `maximum_velocity: 2.10`, `maximum_acceleration: 2.40`, while keeping `maximum_odometry_speed: 1.50` as the true physical overspeed backstop.
  - Lowered `fsm/path_dis` from `0.09` → **`0.07`** (`v_ref = 0.70 m/s < 0.76 m/s`), with `mpc/vx_max = vy_max = 0.8`, `vz_max = 0.45`, `ax_max = ay_max = 1.0`, `az_max = 0.9`.

---

## 8. Indoor SFC Cache `margin` Geometry Trap & `tube/monitor` Fault Trap
- **Symptom**: Indoor SFC cache showed **0% reuse** (`100% R_OUT_OF_SFC`), and enabling `tube/monitor: 1` aborted flights at ~48.9 s with `"tube tracking budget exceeded"`.
- **Root Cause**:
  1. Signed distance from the drone to cached corridor faces in narrow indoor scenes had median **`0.131 m`** (max `0.139 m`). The old `sfc_cache/margin: 0.15 m` was physically impossible to satisfy!
  2. Real-flight `|e_track|` p99 was `0.0287–0.0288 m` (max `0.0324 m`), crossing `r_track = 0.03 m` for 5 consecutive ticks and triggering `TaskFault` when `monitor: 1`.
- **Solution**:
  - Lowered `sfc_cache/margin` from `0.15` → **`0.10 m`** (94% theoretical pass rate, preserving real 10 cm clearance). Achieved **62–75% reuse** and **−64% to −77% SFC generation time**.
  - Set `tube/enabled: false`, `tube/monitor: 0`, `tube/r_track: 0.03` for indoor narrow-gate flight so `EV_TUBE_OVER` stays logged without latching a fatal fault.

---

## 9. `e_track_` Metric Definition & `min_obs` VoxelGrid Overestimation
- **Symptom**: Logged tracking error scaled linearly with speed even when perfectly following the path; logged obstacle clearance appeared inflated.
- **Root Cause**:
  1. `e_track_ = odom_p_ - p_optimal` compared current position against the lookahead target, effectively measuring `|v| * dt` rather than cross-track/path error.
  2. `0.2 m` voxel grid downsampling inflated raw obstacle clearance calculations (`0.05–0.10 m` discrepancy).
- **Solution**: Changed `e_track_` in `our-IPC/src/planner.cpp` to `odom_p_ - follow_path_[astar_index_]`. For clearance reporting, always compute against the true un-inflated obstacle geometry (`check_obstacle_layout.py` / bag analysis).

---

## 10. OSQP Silent Residual Rejection (`strict_solver` + `solver_tolerance` + `normalize_corridor`)
- **Symptom**: Corridor simulation printed `mpc_ok=0` with no obvious QP error.
- **Root Cause**: `mpc.cpp` checks post-solve primal/dual residual `< 1e-3`; without tight solver settings and corridor plane normalization, OSQP returned `Solved` with slightly larger residuals and `mpc.cpp` silently rejected the solution.
- **Solution**: Explicitly set in `param.yaml` and `param_cf2_flight.yaml`:
  ```yaml
  mpc:
    strict_solver: true
    solver_tolerance: 1.0e-06
    solver_max_iterations: 6000
    solver_time_limit: 0.025
    normalize_corridor: true
  ```
- **Result**: Corridor CTBR simulation reached **`mpc_fail = 0`**, **80.4% SFC reuse**, `sfc_mean = 0.098 ms`, `e_ref_p99 = 0.051 m`.

---

## 11. `quadrotor_msgs/PositionCommand` MD5 Mismatch Across Workspaces
- **Symptom**: Nodes silently dropped `/planning/pos_cmd` messages or logged MD5 mismatch errors when running alongside `ego-planner`.
- **Root Cause**: Both `ego-planner` and `our-IPC` (`uav_sim/quadrotor_msgs`) define `quadrotor_msgs/PositionCommand`. Sourcing `ego-planner` last (or building `IPC_ws` while `ego-planner` is sourced) shadowed `our-IPC`'s message definition.
- **Solution**:
  - **Build** `IPC_ws` from a clean shell with **only** `/opt/ros/noetic/setup.bash` sourced.
  - **Run** via `source our_ipc_cf2_support/scripts/env.sh`, which enforces `IPC_ws/devel/setup.bash --extend` **last**.

---

## 12. `checked_frontend_goal.py` Retry Loop & `takeover_wait_timeout` Coupling
- **Symptom**: Valid goals were dropped on a single-tick `fresh_odom` hiccup, or `f1_deadline_guard` forced landing while waiting for the first takeover-safe trajectory.
- **Root Cause**:
  1. `checked_frontend_goal.py` re-checked gates once before publishing and exited `2` on any single-tick blip.
  2. Increasing `takeover_wait_timeout` from `15 s` → `60 s` without raising `airborne_seconds` (from `80 s`) allowed the airborne timer (which starts at `z >= 0.40 m`) to expire before cruise even started.
- **Solution**:
  - Added retry loop inside `checked_frontend_goal.py` waiting up to `max(--wait, 5.0)` seconds across transient blips.
  - Coupled `cf2_paper_flight.launch` defaults: `takeover_wait_timeout := 60`, `tracking_seconds := 40`, `airborne_seconds := 120` (`3 + 8 + 60 + 17 + 5 = 93 s` worst-case budget, `27 s` margin).

---

## 13. `so3_quadrotor` Non-Profile `integration_time_` Drift Causing Growing CTBR Delay & Flip
- **Symptom**: In `map_corridor.launch` / `map_rc.launch` / `map_random.launch` (especially with RViz running), the drone hovered stably while waiting for a goal, then froze for `~0.5 s` after receiving a `3D Goal`, suddenly lurched with delayed angular rates, flipped upside down (`thrust` inverted), and plummeted (e.g. `z = -168 m`). Post-hover drift also appeared after `~12–15 s`.
- **Root Cause**: `uav_sim/uav_simulator/so3_quadrotor/src/so3_quadrotor_nodelet.cpp` hardcoded `steps = 1` per 1000 Hz `ros::Timer` tick whenever `profile_mode_ == false` (no `model_profile` parameter). Under Linux scheduling + RViz + `pcl_render_node` load, dropped timer ticks caused `integration_time_` to fall monotonically behind `ros::Time::now()` (`~50 ms/s` drift, reaching `550 ms` lag after `11 s` idle). Meanwhile `bodyrate_callback` stamped incoming commands with `ros::Time::now() + command_delay_`, and `timer_callback` gated execution on `commands_.front().at <= integration_time_`, injecting an **unboundedly growing artificial control delay** into the CTBR bodyrate loop.
- **Solution**:
  - Kept `profile_mode_ == true` (CF2 simulation) behavior unchanged to preserve delay simulation and clock discontinuity fault checks.
  - For `!profile_mode_`, caught up missed 1 ms substeps (`steps = std::min(100, std::max(0, int(std::floor(elapsed / step + 1e-6))))`, resyncing `integration_time_` if `elapsed < 0 || elapsed > 0.10`) and gated command consumption on `const ros::Time cmd_clock = profile_mode_ ? integration_time_ : callback_now;`.
- **Result**: Eliminated the artificial growing CTBR delay and kept physics running at `1.0x` real-time even after long RViz idle waits or extended post-arrival hovers.

---

## 14. Generic CTBR Simulation (`param.yaml`) Missing `mpc_sim_failure_brake` & `R_u: 0.0` OSQP Spikes Causing Forest Coast-Away Drift
- **Symptom**: Even after fixing Issue 13 (`so3_quadrotor` clock drift), a forest `map_rc.launch` run (`run_20261231_153008.csv`) drifted off-course below ground (`x = 43.58 m`, `z = -15.13 m`) after clicking a low RViz goal `(10.263, 0.737, 0.500)`.
- **Root Cause**: During migration, `map_rc.launch` switched from `use_bodyrate: false` (SO3 position loop) to `use_bodyrate: true` (pure CTBR) and `param.yaml` enabled `strict_solver: true`, without bringing over the paired CTBR settings from `cf2_g01_sim.yaml`:
  1. `mpc/R_u: 0.0` with unlimited OSQP solve time under `strict_solver: true` produced `21–65 ms` solver stalls right after takeoff, pushing the drone into an inflated obstacle cell (`start point in obstacle`) and triggering transient `mpc_ok = 0`.
  2. Without `mpc_sim_failure_brake: true`, `planner.cpp` fell back to `a_optimal = 0` after 10 failed ticks, commanding pure hover thrust (`0.70`) with **zero velocity braking** — the drone coasted at `v = (1.68, 0.40, -1.42) m/s` below `sfc_box_z_min = -0.5 m`, where EMVP failed every tick and MPC could never recover.
- **Solution**:
  - Updated the `sim_failure_brake_` branch in `our-IPC/src/planner.cpp` to clamp braking acceleration/jerk using `mpc_->MotionBounds()` (preserving bit-identical CF2 caps `±0.6 / ±1.2` while letting `param.yaml` brake cleanly within `[-3,-3,-3]..[3,3,2.5]` m/s² and `±10` m/s³) and enforce `sim_brake_z_ = std::max(0.5, odom_p_.z())`.
  - Added `solver_max_iterations: 6000`, `solver_time_limit: 0.025`, `R_u: 0.1`, `mpc_sim_failure_brake: true`, and `mpc_sim_rejoin_gain: 2.0` to `our-IPC/config/param.yaml` (and `solver_max_iterations`/`solver_time_limit`/`R_u: 0.1` to `our-IPC/config/param_real.yaml`).
- **Result**: Eliminated OSQP stalls and coast-away drift across low-altitude and multi-goal `map_rc.launch` CTBR runs.
