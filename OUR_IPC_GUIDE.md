# our-IPC 技术与使用说明

本文档说明 **our-IPC** 规控协同框架的整体结构、核心改进机制、关键参数、ROS 话题接口以及运行日志格式。

---

## 1. 总体架构

our-IPC 将 **规划约束（安全飞行走廊 SFC）** 与 **控制执行（跟踪误差、姿态反馈、执行保护、CTBR 输出）** 通过统一的安全管与事件触发机制耦合在同一闭环中：

```mermaid
flowchart TD
    A["局部点云 / 里程计 / IMU"] --> B["A* 路径规划 + EMVP 凸多面体 SFC"]
    B --> C{"SFC 缓存复用判据<br/>路径版本 / TTL / 覆盖裕度 / 侵入 / 执行异常"}
    C -- "通过" --> D["复用收缩后缓存走廊"]
    C -- "未通过" --> B
    D --> E["滚动 MPC (OsqpEigen)<br/>约束 A p_k + d' ≤ 0"]
    E --> F["微分平坦: R_d, ω_ff, u_th"]
    F --> G["TrackingController<br/>姿态反馈 + 四点执行保护"]
    G --> H["CTBR: AttitudeTarget<br/>(body_rate + thrust, IGNORE_ATTITUDE)"]
    H --> I["uav_sim so3_quadrotor / 实飞飞控"]
    I --> J["在线监控: 跟踪误差 e_ref / 饱和 / 推力残差"]
    J -- "连续超界" --> K["R_CTRL_ABNORMAL<br/>禁复用并触发重建"]
    K --> C
```

---

## 2. 核心改进机制

### 2.1 事件触发安全走廊复用（`include/sfc_cache.h/.cpp`）

每周期在调用 EMVP 生成安全走廊前，先执行 `SFCCache::tryAssign()` 检验缓存走廊是否仍然覆盖当前位置及整个 MPC 预测参考点序列：

1. 缓存有效且未主动失效（非 `R_INIT` / `R_CTRL_ABNORMAL`）；
2. `path_version` 未变化（未发生重规划）；
3. 若启用 `force_period > 0`，距上次周期强制刷新未超期；
4. 若启用 `ttl > 0`，缓存年龄不超过 `ttl`；
5. 若启用 `map_check`，新点云中不存在深入缓存走廊内部超过 `inflate` 的点；
6. 当前位置与预测域各参考点在**收缩后**走廊内的法向裕度均满足 `margin > sfc_cache/margin`。

失效原因枚举（对应日志列 `invalid_reason`）：

| 枚举值 | 名称 | 含义 |
|---|---|---|
| `0` | `R_NONE` | 未失效 / 复用成功 |
| `1` | `R_PATH_VER` | 路径版本变化（重规划） |
| `2` | `R_MAP_INTRUSION` | 地图侵入（突发障碍进入走廊内部） |
| `3` | `R_COVERAGE` | 预测参考点覆盖不足 |
| `4` | `R_OUT_OF_SFC` | 当前位置超出缓存走廊 |
| `5` | `R_TTL` | 缓存超过最大寿命 TTL |
| `6` | `R_CTRL_ABNORMAL` | 执行侧异常（跟踪误差连续超界） |
| `7` | `R_INIT` | 无可用缓存（初始或已清空） |
| `8` | `R_PERIODIC` | 固定周期强制刷新 |

### 2.2 安全管几何收缩与在线监控

总安全管半径由各误差分项累加：

$$
r_{\text{tube}} = r_{\text{body}} + r_{\text{map}} + r_{\text{loc}} + r_{\text{delay}} + r_{\text{track}} + r_{\text{extra}}
$$

EMVP 输出的半空间平面 $a_i^\top p + d_i \le 0$ 未必归一化，因此在 `sfc_cache::shrinkPlanes()` 中按法向范数精确内推：

$$
d_i' = d_i + \|a_i\|_2 \, r_{\text{tube}}
$$

使收缩后约束 $a_i^\top p + d_i' \le 0$ 严格留出 $r_{\text{tube}}$ 安全裕度。在线监控使用速度自适应阈值：

$$
\text{thr}(v) = r_{\text{track}} + k_v \|v\|_2
$$

- 当参考跟踪误差 $e_{\text{ref}} > \text{thr}(v)$ 连续达到 `monitor_n` 个周期，置位执行异常并令缓存以 `R_CTRL_ABNORMAL` 失效重建；
- 连续回界达到 `monitor_ok_n` 个周期后自动解除异常。
- 若开启 `tube/conservative=true` 与 `hover_esti=true`，还会根据推力残差与推力系数偏移在线叠加 $r_{\text{extra}}$。

### 2.3 姿态反馈与四点执行保护（`include/tracking_controller.h`）

微分平坦输出期望姿态 $R_d$、期望角速度前馈 $\omega_{\text{ff}}$ 与归一化推力 $u_{\text{th}}$ 后，经 `TrackingController::compute()` 处理：

- **姿态反馈（`tracking/feedback`）**：
  $$
  e_R = \frac{1}{2} \operatorname{vee}(R_d^\top R - R^\top R_d), \qquad
  \omega_{\text{cmd}} = R^\top R_d\,\omega_{\text{ff}} - k_R \begin{bmatrix} e_{R,x} \\ e_{R,y} \\ 0 \end{bmatrix}
  $$
  航向角由独立通道闭合：
  $$
  \omega_{\text{cmd},z} \leftarrow \omega_{\text{cmd},z} + k_{\text{yaw}} \operatorname{wrap}(\psi_{\text{ref}} - \psi)
  $$
- **四点执行保护（`tracking/protection`）**：
  1. **加速度范数下界**（`acc_min`）：防止归一化除零；
  2. **横轴奇异保护**（`axis_sin_min`）：避免 $\|z_B \times x_C\| \to 0$ 时横轴失稳；
  3. **角速度发布限幅**（`rate_limit_xy`、`rate_limit_z`）；
  4. **推力统一限幅**（`[thrust_min, thrust_max]`）：发布值与推力估计记录保持一致。

### 2.4 CTBR 接口与 `uav_sim` 内环桥接

`our_ipc_node` 通过 `px4ctrl`（默认 remap 至 `/mavros/setpoint_raw/attitude`）发布 `mavros_msgs/AttitudeTarget`：

- `type_mask` 置位 `IGNORE_ATTITUDE`（使用 `body_rate` + `thrust`）；
- `uav_sim` 中的 `so3_quadrotor` 节点在 `use_bodyrate:=true`（三个仿真地图 launch 默认已开启）时直接订阅该话题，通过角速度内环增益 `rate_loop_gain` 与标定悬停推力 `hover_thrust` 驱动四旋翼动力学模型。

---

## 3. 关键参数说明

### 3.1 `our-IPC/config/param.yaml`（常规仿真）

| 参数组 | 参数 | 默认值 | 说明 |
|---|---|---|---|
| `sfc_cache` | `enabled` | `true` | 开启事件触发 SFC 缓存 |
| `sfc_cache` | `ttl` | `0.5` | 缓存最大寿命（s，`<=0` 关闭） |
| `sfc_cache` | `margin` | `0.15` | 复用最小安全裕度（m） |
| `sfc_cache` | `map_check` | `false` | 地图侵入检测（`param_avoid.yaml` 默认 `true`） |
| `sfc_cache` | `inflate` | `0.15` | 侵入深度阈值（m） |
| `tube` | `enabled` | `true` | 开启安全管收缩与监控 |
| `tube` | `r_body / r_map / r_loc / r_delay / r_track` | `0.10 / 0.05 / 0.0 / 0.05 / 0.05` | 各误差预算分项（m） |
| `tube` | `r_track_kv` | `0.10` | 监视阈值速度增益（s） |
| `tube` | `monitor_n / monitor_ok_n` | `5 / 15` | 异常触发与解除连续周期数 |
| `tube` | `conservative` | `false` | 推力残差在线保守化开关 |
| `tracking` | `feedback / protection` | `true / true` | 姿态反馈与四点执行保护开关 |
| `tracking` | `kR / kYaw` | `10.0 / 10.0` | roll/pitch 与 yaw 反馈增益（1/s） |
| `tracking` | `rate_limit_xy / rate_limit_z` | `3.0 / 1.5` | 角速度限幅（rad/s） |
| `tracking` | `thrust_min / thrust_max` | `0.08 / 0.9` | 归一化推力限幅 |
| `mpc` | `horizon / step` | `15 / 0.1` | 预测步数与步长（s） |
| `mpc` | `strict_solver / solver_tolerance / normalize_corridor` | `true / 1e-6 / true` | 启用严格 OSQP 求解、对称化 Hessian 与半空间法向归一化 |
| `mpc` | `R_p / R_u_con / R_pN / R_vN / R_aN` | `1000 / 0.2 / 2000 / 1000 / 1000` | MPC 状态与平滑权重 |

### 3.2 仿真侧 `uav_sim/test_interface/launch/*.launch`

| 参数 | 默认值 | 说明 |
|---|---|---|
| `use_bodyrate` | `true` | `true` 消费 `our-IPC` 的 CTBR 指令；`false` 回退 `so3_controller` |
| `hover_thrust` | `0.7` | 仿真标定悬停归一化推力 |
| `rate_loop_gain` | `100.0` | 仿真角速度内环增益（1/s） |
| `map_config` | `rrt_corridor.yaml` | `map_random.launch` 使用的随机/手工地图 YAML |

---

## 4. 主要 ROS 话题

| 方向 | 节点内名称 | 默认 remap | 类型 | 说明 |
|---|---|---|---|---|
| 订阅 | `local_pc` | `/pcl_render_node/cloud` | `sensor_msgs/PointCloud2` | 局部点云（实飞默认 `/cloud_registered`） |
| 订阅 | `odom` | `/lidar_slam/odom` | `nav_msgs/Odometry` | 里程计状态 |
| 订阅 | `imu` | `/lidar_slam/imu` | `sensor_msgs/Imu` | IMU 数据 |
| 订阅 | `goal` | `/goal` | `geometry_msgs/PoseStamped` | 目标点 |
| 发布 | `px4ctrl` | `/mavros/setpoint_raw/attitude` | `mavros_msgs/AttitudeTarget` | CTBR 控制指令 |
| 发布 | `cmd` | `/planning/pos_cmd` | `quadrotor_msgs/PositionCommand` | 位置/速度/加速度前馈指令 |
| 发布 | `sfc` | `/mkr_arr` | `visualization_msgs/MarkerArray` | 安全走廊可视化 |
| 发布 | `astar_path` | `/astar/path` | `nav_msgs/Path` | A* 路径可视化 |
| 发布 | `mpc_path` | `/mpc/path` | `nav_msgs/Path` | MPC 预测轨迹可视化 |

---

## 5. 运行日志与事件位掩码

每次运行默认向 `~/.ros/our_ipc_logs/<run_tag>_<timestamp>.csv` 写入逐周期数据（可通过 `log_dir:=` 修改）。

`event` 列按位或记录以下事件：

| 位 | 名称 | 说明 |
|---|---|---|
| `1 << 0` | `EV_NEW_GOAL` | 收到新目标点 |
| `1 << 1` | `EV_REPLAN` | 路径被阻塞，触发重规划 |
| `1 << 2` | `EV_MPC_INFEASIBLE` | MPC/QP 求解失败 |
| `1 << 3` | `EV_THRUST_SAT` | 推力触发饱和限幅 |
| `1 << 4` | `EV_RATE_SAT` | 角速度触发饱和限幅 |
| `1 << 5` | `EV_TRACK_ERR` | 跟踪误差超出 `track_err_limit` |
| `1 << 6` | `EV_OUT_SFC` | 当前位置不在安全走廊内 |
| `1 << 7` | `EV_PROTECT` | 执行保护触发 |
| `1 << 8` | `EV_TUBE_OVER` | `e_ref` 超出速度自适应安全管阈值 |
| `1 << 9` | `EV_RES_HIGH` | 推力残差超出正常阈值 |
| `1 << 10` | `EV_MPC_BRAKE` | QP 失败制动保护触发 |

---

## 6. 常见问题

- **启动 `fast_avoid.launch` 后不输出 CSV**：`fast_avoid` 默认仅在终端打印 `minimum distance`，如需保存文件可传入参数 `/fast_avoid/output_csv`。
- **窄通道（宽度 1.0–1.2 m）路径不可行**：将 `astar_expand_dyn` 调小（如 `roslaunch our_ipc our-ipc.launch astar_expand_dyn:=0.25`）。
- **静态环境频繁触发地图侵入重建**：保持 `sfc_cache_map_check:=false`（`param.yaml` 默认值）；动态/突发障碍场景使用 `param_avoid.yaml` 或传 `sfc_cache_map_check:=true`。
- **编译时找不到 `backward.hpp`**：执行 `sudo apt-get install libdw-dev` 并将 `backward.hpp` 安装至 `/usr/include/`。
- **更多实飞与标定排查**：见 [docs/REAL_FLIGHT_GUIDE.md](docs/REAL_FLIGHT_GUIDE.md)、[docs/CALIBRATION_GUIDE.md](docs/CALIBRATION_GUIDE.md) 与 [docs/KEY_ISSUES_AND_SOLUTIONS.md](docs/KEY_ISSUES_AND_SOLUTIONS.md)（涵盖 `crazyswarm_server` NatNet/Nokov 退出段错误、USB 链路 v23–v27 调度修复、`velocity_window`、`constraint_slack`、`sfc_cache/margin`、`quadrotor_msgs` MD5 等全部关键问题）。
