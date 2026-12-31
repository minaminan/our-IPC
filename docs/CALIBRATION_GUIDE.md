# Calibration Guide: Attitude Alignment (`C`) & Hover Thrust (`hover_perc`)

This guide provides the executable, controller-independent calibration procedures for Crazyflie 2.1 + Nokov mocap. Re-run whenever markers are re-glued, the airframe/motors change, or a new battery pack is introduced.

---

## 0. Problem Definition

Nokov outputs the marker-group pose $R_{\text{world\_marker}}$, whereas the controller expects the true body frame:

$$R_{\text{world\_body}} = R_{\text{world\_marker}} \cdot C,\qquad C = \mathrm{Rot}(\phi, \theta, \psi)$$

Leaving $C = I$ turns a small mounting tilt $\alpha$ into a constant horizontal force error ($\approx 0.078\ \text{m/deg}$ under pure PD). After proper alignment on CF2, hover/terminal bias dropped from `8.7–10.9 cm` to `0.77–1.09 cm`.

---

## 1. Environment Preparation

1. Reboot CF2, **remove propellers**, stay **DISARMED**, close `cfclient`.
2. Source workspaces in order (`IPC_ws` last):
   ```bash
   source /home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/scripts/env.sh
   ```

---

## 2. Step A — Rigid-Body ID Check (~1 min)

```bash
bash $(rospack find our_ipc_cf2_support)/scripts/nokov_id_probe.sh 10.1.1.198
```

Confirm `cf2` is tracked. If the Nokov asset ID changed, update all 3 YAMLs identically:
- `our_ipc_cf2_support/config/nokov_cf2_pose_only.yaml`
- `/home/nan/planning/nokov_mocap_ws/src/mocap_nokov/config/mocap.yaml`
- `/home/nan/planning/ego-planner/src/ego_crazyswarm_bridge/config/nokov_cf2_pose_only.yaml`

---

## 3. Step B — World Vertical Tilt Check (~2 min, prop-off)

Terminal A (read-only sensors, no planner/bridge/ARM):
```bash
roslaunch our_ipc_cf2_support cf2_attitude_check.launch
```

Terminal B (keep stationary for 30–40 s):
```bash
TILT_BAG="$HOME/cf2_world_tilt_$(date +%m%d_%H%M%S).bag"
rosbag record -O "$TILT_BAG" /mocap/odom /cf2/imu_diag /cf2/rate_diag /rosout
```

Analyze:
```bash
rosrun our_ipc_cf2_support world_vertical_tilt_check.py "$TILT_BAG"
```

- **Gate**: `<= 1°` PASS, `1–2°` WARN, `> 2°` FAIL.
- If `> 2°`, re-level the Nokov world frame — do **not** absorb world tilt into `C`.
- If `/cf2/imu_diag` is silent, power-cycle the CF2 and relaunch.

---

## 4. Step C — 6-Pose Attitude Alignment `C` (Total <= 5 min!)

> **Nokov 360 s silent drop warning**: On this Nokov setup, `mocap_node` can silently stop publishing at ~360 s without exiting or logging an error. Keep `mocap_stream_watchdog.py` open and finish all 6 poses within **5 minutes**.

Terminal A:
```bash
roslaunch our_ipc_cf2_support cf2_attitude_check.launch
```

Terminal C (**mandatory watchdog**):
```bash
rosrun our_ipc_cf2_support mocap_stream_watchdog.py
```

Verify streams before recording:
```bash
timeout 5 rostopic hz /cf2/rate_diag /cf2/imu_diag /cf2/attitude_diag /mocap/odom
rostopic echo -n1 /cf2/supervisor   # must NOT contain ARMED
```

Terminal B:
```bash
FRAME_BAG="$HOME/cf2_frame_align_$(date +%m%d_%H%M%S).bag"
rosbag record -O "$FRAME_BAG" \
  /mocap_node/cf2/pose /mocap/odom /tf \
  /cf2/attitude_diag /cf2/rate_diag /cf2/imu_diag /cf2/supervisor /rosout
```

### 6-Pose Sequence (30 s rest each, hands off, step back)

| Segment | Action | Rest |
|---|---|---|
| P1 | Flat (heading A) | 30 s |
| P2 | Right-low / left-high ~22° (heading A) | 30 s |
| P3 | Nose-up ~22° (heading A) | 30 s |
| P4 | Rotate in place +90° → Flat (heading A+90°) | 30 s |
| P5 | Right-low / left-high ~22° (heading A+90°) | 30 s |
| P6 | Nose-up ~22° (heading A+90°) | 30 s |

Record 20 s extra after P6, then `Ctrl-C`.

### Coverage Check & Fit
```bash
rosbag info "$FRAME_BAG" | grep -E "duration|/mocap/odom|/cf2/imu_diag|/cf2/rate_diag"

rosrun our_ipc_cf2_support diagnose_cf2_frame_alignment.py "$FRAME_BAG" \
  --output "${FRAME_BAG%.bag}_alignment.json"

python3 $(rospack find our_ipc_cf2_support)/scripts/calibration_helpers/_s5_ground_analysis.py \
  "$FRAME_BAG" --candidates "${FRAME_BAG%.bag}_alignment.json"
```

### Acceptance Gates
| Metric | Requirement |
|---|---|
| `fit_identifiable` | `true` |
| Independent poses / condition number | `>= 6` / `<= 50` |
| Max residual / hold-out / transform change | All `<= 1°` (check **max**, not mean) |
| Form comparison | `C` (right-multiply) clearly smallest (`< 0.6°`) |
| Delta vs current `C` | If `max(|Δroll|, |Δpitch|) <= 0.5°`, keep current `C` |

### Apply & Operational Rules
1. Write full-precision `mocap.body_align_rpy_deg: [r, p, y]` into `our_ipc_cf2_support/config/param_cf2_flight.yaml` (YAML is read at node startup; no rebuild needed).
2. Check consistency:
   ```bash
   python3 $(rospack find our_ipc_cf2_support)/scripts/calibration_helpers/_s5_apply_check.py \
     "${FRAME_BAG%.bag}_alignment.json"
   ```
3. **Viscoelasticity settle rule**: Hot-glue / foam-mounted markers shift slightly under handling. Always wait **>= 30–60 s** hands-off after placing/moving the drone before fitting or trusting static tilt checks.
4. **Never reverse-tune `C` from a single flight's error** without verifying hover equilibrium first; only apply the flight-hover inversion when the ground fit passes and independent hover flights confirm a consistent bias.

---

## 5. Step D — Hover Thrust Workpoint (`hover_perc`)

High-level hover (`controller=1`, **no takeover**, **no goal**):
1. Fly a steady 20–30 s hover at `0.55–0.60 m` while recording `/cf2/hover`, `/mocap/odom`, `/cf2/log1`.
2. Run:
   ```bash
   rosrun our_ipc_cf2_support calibrate_hover_seed.py "$CAL_BAG" \
     --output-dir "$HOME/.ros/our_ipc_logs/hover_calibration"
   ```
   Or wrap measurement + YAML update in one step:
   ```bash
   rosrun our_ipc_cf2_support recalibrate_hover_workpoint.py "$CAL_BAG" \
     --planner-yaml $(rospack find our_ipc_cf2_support)/config/param_cf2_flight.yaml \
     --bridge-yaml $(rospack find our_ipc_cf2_support)/config/cf2_bridge_live.yaml \
     --apply
   ```
3. **Important rules**:
   - The MPC→CTBR path reads top-level **`hover_perc`** (and bridge reads **`hold_thrust`**). Both MUST match (currently **`0.3979`**). `bodyrate/hover_u` is unused by MPC.
   - Because `cf2_flight_stack.launch` overrides `/our_ipc_node/hover_perc` and bridge `hold_thrust` from `$(arg hover_perc)`, after changing `hover_perc` in YAML also pass `hover_perc:=<new>` when launching `cf2_paper_flight.launch` / `cf2_gate_interactive.launch` / `cf2_ground_check.launch` (or update the launch default).
   - Thrust scales quadratically with raw PWM:
     $$\text{raw} = 60000\sqrt{u}\quad\Longleftrightarrow\quad u = \left(\frac{\text{raw}}{60000}\right)^2$$
   - At least **3 valid 5 s windows** in the same 50 mV battery band are required for a candidate.
   - `hover_perc` depends on the battery pack voltage (~0.3856 at 3710 mV vs ~0.3979–0.4213 on fresh 3820–3880 mV packs); re-measure whenever switching packs or changing hardware weight.
