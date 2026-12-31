# 仿真实验运行指南（`our-IPC`）

本文档提供全部 4 种仿真模式的**可直接复制运行**命令，以及常见踩坑提示。

---

## 0. 环境准备（每个新终端必执行）

> **路径说明**：不要在未 `source` 前执行 `source $(rospack find ...)`，否则找不到包；仿真只需 `source` `IPC_ws/devel/setup.bash`。

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
```

### 重要：避免端口 `11311` 被 Gazebo / 旧 `rosmaster` 占用

若本机默认 `11311` 端口存在旧 master（尤其是 `/use_sim_time=true` 且 `/clock` 无发布），仿真节点会**完全卡住不动**。建议在每个仿真终端加上独立端口：

```bash
export ROS_MASTER_URI=http://localhost:11341
```

单命令启动（如 `cf2_experiment.launch`）也可直接传 `--port=11341`，无需提前开 `roscore`。

---

## 1. 模式一：CF2 动力学闭环仿真（推荐，一条命令）

使用 `our_ipc_cf2_support` 自带的 CF2 动力学模型、CTBR 内环桥和 6 张内置地图（无需另外起仿真器终端）。

### 带 RViz 可视化运行

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
roslaunch --port=11341 our_ipc_cf2_support cf2_experiment.launch scenario:=s3 group:=g11
```

### 无头运行 + 到点自动退出 + 保存结果

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
roslaunch --port=11341 our_ipc_cf2_support cf2_experiment.launch \
  scenario:=s3 group:=g11 \
  use_rviz:=false exit_after_reached:=true \
  output_dir:=/tmp/cf2_s3_g11
```

### 仿真结果分析（生成 `analysis.json` 与 `overview.png`）

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
rosrun our_ipc_cf2_support analyze_cf2_g01.py /tmp/cf2_s3_g11
```

### 场景（`scenario`）与对照组（`group`）说明

| `scenario` | 地图 / 场景 | 默认目标 `(x, y, z)` |
|---|---|---|
| `s1` | `open.yaml`（空场） | `(0, 9, 1)` |
| `s2` | `forest_sparse_seed609.yaml`（稀疏林地） | `(0, 9, 1)` |
| `s3` | `forest_dense_seed609.yaml`（稠密林地） | `(0, 9, 1)` |
| `s3_624` / `s3_625` / `s3_626` | `forest_dense_seed624/625/626.yaml`（论文核心表 1 三张固定密林图） | `(0, 9, 1)` |
| `s4w10` | `corridor_w10.yaml`（1.0 m 窄通道） | `(8.5, 0, 1)` |
| `s4w12` | `corridor_w12.yaml`（1.2 m 窄通道） | `(8.5, 0, 1)` |
| `s4w15` | `corridor_w15.yaml`（1.5 m 窄通道） | `(8.5, 0, 1)` |
| `s5` | `open.yaml` + `fast_avoid` 突发障碍 | `(9, 0, 1)` |

| `group` | SFC 缓存 | 姿态反馈与执行保护 | `r_tube` 安全管 | `monitor` |
|---|---|---|---|---|
| `g00` | 关 | 关 | 关 | `0` |
| `g10` | 开 | 关 | 关 | `0` |
| `g01` | 关 | 开 | 关 | `0` |
| `g11` | 开 | 开 | 开 | `1` |
| `aba` / `abb` / `abc` / `abd` | 开 | 开 | 按消融定义 | `0 / 0 / 1 / 1` |

常用覆盖参数：`thrust_scale:=1.0`、`cache_ttl:=0.5`、`force_period:=0.0`、`r_track:=0.05`、`hover_esti:=false`、`tube_conservative:=false`。

### 速度调节（CF2 仿真默认较保守）

冻结配置 [cf2_g01_sim.yaml](file:///home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/config/cf2_g01_sim.yaml) 的室内默认值是 `fsm/ref_dis=1`、`fsm/path_dis=0.03`、`mpc/step=0.1`，名义巡航速度仅 **`0.30 m/s`**（飞 `9 m` 约需 `42 s`）。如需加快仿真飞行速度，直接在命令行传 `cruise_speed`（会同步调整 `ref_dis`/`path_dis`/`sfc_box_xy` 及水平速度/加速度/jerk 上下界）：

```bash
# 推荐：名义 1.0 m/s（也可试 1.5 m/s）
roslaunch --port=11341 our_ipc_cf2_support cf2_experiment.launch \
  scenario:=s3 group:=g11 cruise_speed:=1.0

# 精细覆盖（显式参数优先级高于 cruise_speed）
roslaunch --port=11341 our_ipc_cf2_support cf2_experiment.launch \
  scenario:=s3 group:=g11 path_dis:=0.07 vx_max:=0.8 vy_max:=0.8 \
  ax_max:=1.0 ay_max:=1.0 ux_max:=2.0 uy_max:=2.0
```

### 复现论文核心表 1（`20261111_paper_core_v1`：`seed624/625/626` + M3/预算/监控）

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
roslaunch --port=11341 our_ipc_cf2_support cf2_experiment.launch \
  scenario:=s3_624 group:=abd \
  tracking_kR:=3.5 consistent_speed_budget:=true enforce_reference_window:=true \
  align_previous_plan:=true delay_accounting:=residual sfc_map_check:=false \
  use_rviz:=false exit_after_reached:=true output_dir:=/tmp/paper_s3_624_abd
```

---

## 2. 模式二：通用走廊 / 林地 CTBR 闭环仿真（两终端）

### 走廊场景（`map_corridor.launch`）

终端 1（仿真器，默认 `use_bodyrate:=true`）：

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11341
roslaunch test_interface map_corridor.launch
```

终端 2（规划控制 + RViz）：

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11341
roslaunch our_ipc our-ipc.launch
```

- RViz 中用 **`3D Goal`** 工具点选目标即可飞行；
- 名义巡航速度约为 `ref_dis × 0.5 m/s`（`our-ipc.launch` 默认 `ref_dis:=6` → `3.0 m/s`），可在启动时调整（如 `roslaunch our_ipc our-ipc.launch ref_dis:=8`）；
- 若改用无头启动 `roslaunch our_ipc our-ipc_headless.launch run_tag:=corridor_test`，可在第 3 个终端发目标：

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11341
rostopic pub -1 /goal geometry_msgs/PoseStamped \
  "{header: {frame_id: world}, pose: {position: {x: 15.0, y: 0.0, z: 1.0}, orientation: {w: 1.0}}}"
```

### 林地场景（`map_rc.launch`）

终端 1：

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11341
roslaunch test_interface map_rc.launch
```

终端 2：

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11341
roslaunch our_ipc our-ipc.launch
```

---

## 3. 模式三：随机 / 定制地图仿真（内置 6 张 YAML 地图）

内置地图位于 `our_ipc_cf2_support/config/maps/`：
- `open.yaml`
- `forest_sparse_seed609.yaml`
- `forest_dense_seed609.yaml`
- `corridor_w10.yaml`
- `corridor_w12.yaml`
- `corridor_w15.yaml`

终端 1：

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11341
roslaunch test_interface map_random.launch \
  map_config:=$(rospack find our_ipc_cf2_support)/config/maps/forest_dense_seed609.yaml
```

终端 2（带 RViz 用 `our-ipc.launch`；无头用 `our-ipc_headless.launch`）：

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11341
roslaunch our_ipc our-ipc.launch
# 或无头：roslaunch our_ipc our-ipc_headless.launch run_tag:=random_test
```

---

## 4. 模式四：突发障碍动态避障测试（两终端，自动发目标）

终端 1（默认启用地图侵入检测；无头加 `use_rviz:=false`）：

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11341
roslaunch our_ipc our-ipc_avoid.launch
```

终端 2（自动发布目标 `(10, 0, 1)` 并在终端打印 `minimum distance`）：

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11341
roslaunch our_ipc fast_avoid.launch
```

---

## 5. 一键对比脚本与抗扰测试

### 成对消融对比（自动运行并打印指标对照表）

```bash
# 模式可选：corridor | forest | forest_v1 | avoid（第 2 参数为独立端口）
bash /home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/scripts/demo_sim.sh corridor 11390
bash /home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/scripts/demo_sim.sh forest   11390
bash /home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/scripts/demo_sim.sh avoid    11390
```

### 悬停抗扰脉冲测试（向 `/so3_quadrotor/disturbance` 注入力矩脉冲）

仿真器与 `our-ipc.launch` 运行并悬停后，另开终端执行：

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11341
rosrun our_ipc_cf2_support disturbance_test.py /tmp/dist_test 0.2 0.15 x
```

---

## 6. 运行单元测试

### C++ 单元测试（10/10）

```bash
cd /home/nan/planning/IPC_ws/build/our-IPC/our-IPC
ctest --output-on-failure
```

### Python 单元测试（59/59）

```bash
source /home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/scripts/env.sh
python3 -m unittest discover -s $(rospack find our_ipc_cf2_support)/test -v
```

---

## 7. 与旧文档对照（原 `ipc` / `ipc_cf2_support` 已重命名）

如果你参考的是 [paper_drafts](file:///home/nan/planning/IPC_ws/paper_drafts) 里的旧笔记，请注意包名与启动文件名已统一为：
- `ipc` → `our_ipc`
- `ipc_node` → `our_ipc_node`
- `ipc_cf2_support` → `our_ipc_cf2_support`
- `ipc.launch` / `ipc_headless.launch` / `ipc_avoid.launch` → `our-ipc.launch` / `our-ipc_headless.launch` / `our-ipc_avoid.launch`
- `mars_uav_sim` → `uav_sim`
