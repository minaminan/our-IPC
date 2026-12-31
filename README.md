# our-IPC

**our-IPC** 是一个面向四旋翼自主避障与抗扰飞行的规控协同框架，在 **A\* + EMVP 安全飞行走廊（SFC）+ 滚动 MPC** 基础规划控制架构上，集成了以下核心改进，并默认在仿真与实飞配置中启用：

1. **事件触发安全走廊复用（Event-Triggered SFC Reuse）**：基于路径版本、TTL 寿命、安全裕度覆盖与地图侵入检测，仅在整段预测域失效时重建凸多面体走廊，显著降低 SFC 计算开销。
2. **安全管几何收缩与在线监控（Safety Tube & Online Monitoring）**：以分项误差预算 $r_{\text{tube}}$ 沿法向内收半空间约束，并结合速度自适应误差阈值与连续超界/回界滞回判据，实时联动走廊复用失效与恢复。
3. **姿态反馈与四点执行保护（Attitude Feedback & Execution Protection）**：在微分平坦前馈上叠加 roll/pitch 姿态误差反馈与独立 yaw 回路，并提供加速度范数下界、横轴奇异保护、角速度限幅与推力统一限幅。
4. **CTBR 闭环控制接口（Collective Thrust and Body Rate）**：规划控制节点直接输出 `mavros_msgs/AttitudeTarget`（`IGNORE_ATTITUDE`：机体角速度 + 归一化推力），配套 `uav_sim` 的 `so3_quadrotor` 角速度内环桥接模块，支持全链路闭环仿真。

详细技术原理、公式、参数调优说明、话题接口与日志格式见 [OUR_IPC_GUIDE.md](OUR_IPC_GUIDE.md)。

实飞、仿真与标定文档：
- [docs/SIMULATION_GUIDE.md](docs/SIMULATION_GUIDE.md) — 仿真实验完整运行手册（CF2 动力学 / 走廊 / 林地 / 随机地图 / 突发障碍）
- [docs/REAL_FLIGHT_GUIDE.md](docs/REAL_FLIGHT_GUIDE.md) — Crazyflie 2.1 + Nokov + Crazyswarm CTBR 实飞手册
- [docs/CALIBRATION_GUIDE.md](docs/CALIBRATION_GUIDE.md) — 姿态对齐 `C` 与悬停工作点 `hover_perc` 标定指南
- [docs/KEY_ISSUES_AND_SOLUTIONS.md](docs/KEY_ISSUES_AND_SOLUTIONS.md) — 仿真与实飞关键问题及已验证解决方案汇总

---

## 一、目录结构

> **命名约定（ROS Catkin REP-144）**：仓库与核心包目录使用 `our-IPC`，启动文件使用 `our-ipc*.launch`；ROS 包名、可执行文件、节点与参数命名空间统一为 `our_ipc` / `our_ipc_node`，C++ 命名空间为 `our_ipc`，仿真包组目录为 `uav_sim`。

```text
our-IPC/
├── README.md                          # 本说明文件
├── OUR_IPC_GUIDE.md                   # 技术原理、参数说明与接口手册
├── .gitignore
├── our-IPC/                           # ROS 包名: our_ipc
│   ├── CMakeLists.txt
│   ├── package.xml
│   ├── src/
│   │   ├── main.cpp                   # our_ipc_node 入口
│   │   ├── planner.h / planner.cpp    # 主规控框架（SFC 复用 + 安全管 + 微分平坦 + CTBR）
│   ├── include/
│   │   ├── sfc_cache.h / .cpp         # 事件触发 SFC 缓存、几何收缩与侵入检测
│   │   ├── tracking_controller.h      # 姿态反馈 + 角速度/推力限幅执行保护
│   │   ├── mpc.h / .cpp               # 基于 OsqpEigen 的三阶积分滚动 MPC
│   │   ├── mpc_plan_reuse.h           # 旧解认证与恢复辅助
│   │   ├── astar.h / .cpp             # 栅格节点与数据结构
│   │   ├── local_astar.h / .cpp       # 局部占据栅格与 A* 路径规划
│   │   ├── bodyrate_reference_model.h # 推力模型与参考采样辅助
│   │   ├── mode2_controller.h         # 可选平滑参考控制器辅助
│   │   ├── simulation_budget_alignment.h
│   │   ├── simulation_feasibility_window.h
│   │   ├── task_ctbr_safety.h         # CTBR 超时与安全闸门
│   │   ├── task_state_estimator.h     # 因果速度拟合加速度估计
│   │   ├── fault_sustain.h            # 证据质量类故障持久化滤波
│   │   └── polytope/                  # EMVP 凸多面体走廊生成库
│   ├── config/
│   │   ├── param.yaml                 # 常规仿真参数（默认开启全部改进）
│   │   ├── param_avoid.yaml           # 突发障碍避障参数（默认开启侵入检测）
│   │   ├── param_real.yaml            # MAVROS 实飞参考参数
│   │   ├── env.rviz / fast_obs.rviz / env_real.rviz
│   ├── launch/
│   │   ├── our-ipc.launch             # 常规仿真规划控制节点 + RViz
│   │   ├── our-ipc_headless.launch    # 无 GUI 仿真启动文件
│   │   ├── our-ipc_avoid.launch       # 突发障碍避障 + perfect_tracker + RViz
│   │   ├── our-ipc_real.launch        # 实飞 MAVROS CTBR 接口
│   │   ├── our-ipc_cf2.launch         # CF2 + Crazyswarm + Nokov CTBR 接口
│   │   └── fast_avoid.launch          # 突发障碍测试环境节点
│   └── test/
│       ├── fast_avoid.cpp             # 突发障碍生成与最小距离评测节点
│       └── *_test.cpp                 # 单元测试（安全管、反馈、复用、MPC 守卫等）
├── our_ipc_cf2_support/               # 自包含 CF2.1 实飞与动力学仿真支持包
│   ├── ctbr_runtime/                  # v27 patched crazyswarm_server + Nokov-only mocap + bridge 源码与构建脚本
│   ├── config/                        # v20 实飞/仿真 YAML、RViz 及 maps/ 场景配置
│   ├── launch/                        # cf2_paper_flight / cf2_gate_interactive / cf2_ground_check / cf2_experiment 等
│   ├── scripts/                       # env.sh、安全守护、标定、诊断、bag 分析及仿真辅助脚本
│   └── test/                          # Python 单元测试（姿态对齐、守护、bridge 契约等）
├── docs/                              # 仿真/实飞/标定指南与关键问题记录
│   ├── SIMULATION_GUIDE.md
│   ├── REAL_FLIGHT_GUIDE.md
│   ├── CALIBRATION_GUIDE.md
│   └── KEY_ISSUES_AND_SOLUTIONS.md
└── uav_sim/                           # 四旋翼仿真环境
    ├── README.md
    ├── quadrotor_msgs/                # ROS 消息包: quadrotor_msgs
    ├── test_interface/                # 仿真场景 launch 与配置
    ├── perfect_drone_sim/             # 理想跟踪器（用于突发障碍测试）
    ├── rviz_plugins/                  # RViz 工具插件
    └── uav_simulator/                 # so3_quadrotor(含 CTBR 内环桥)、local_sensing、map_generator 等
```

---

## 二、环境依赖

- **系统与 ROS**：Ubuntu 20.04 + ROS Noetic（`mavros`、`pcl_ros`、`eigen_conversions`、`nodelet` 等）
- **基础库**：`Eigen3 >= 3.3.4`、`PCL >= 1.8`、`yaml-cpp`、`tbb`、`libdw-dev`
- **fmt**：`libfmt.so`（已安装至 `/usr/local/lib` 并可在编译时链接 `rosfmt`）
- **OSQP (< 0.6.3)** 与 **OSQP-Eigen**：
  - [osqp](https://github.com/osqp/osqp)（推荐 `< 0.6.3`）
  - [osqp-eigen](https://github.com/robotology/osqp-eigen)
- **backward-cpp**（可选调试）：`backward.hpp` 放置于 `/usr/include/`

---

## 三、编译

```bash
mkdir -p our_ipc_ws/src
cd our_ipc_ws/src
git clone https://github.com/minaminan/our-IPC.git
cd ..
source /opt/ros/noetic/setup.bash
catkin_make -j$(nproc)
source devel/setup.bash
```

运行全部 C++ 单元测试：

```bash
cd build/our-IPC/our-IPC
ctest --output-on-failure
```

---

## 四、快速运行

> **每个新终端先加载工作区环境**（路径若不在 `/home/nan/planning/IPC_ws`，请替换为你的工作区路径）：
> ```bash
> source /home/nan/planning/IPC_ws/devel/setup.bash
> ```
> 若本机默认 `11311` 端口已被 Gazebo 等程序占用（例如 `/use_sim_time=true` 且 `/clock` 无发布），仿真会卡住。此时在**每个仿真终端**额外执行：
> ```bash
> export ROS_MASTER_URI=http://localhost:11341
> ```
> 单命令启动也可直接加 `--port=11341`。完整参数说明与场景列表见 [docs/SIMULATION_GUIDE.md](docs/SIMULATION_GUIDE.md)。

### 1. CF2 动力学闭环仿真（推荐，一条命令）

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash

# 带 RViz（场景 s1/s2/s3/s3_624..626/s4w10..15/s5，组别 g00/g10/g01/g11/aba-abd）
roslaunch --port=11341 our_ipc_cf2_support cf2_experiment.launch scenario:=s3 group:=g11

# 默认室内配置仅 0.30 m/s；想飞更快可加 cruise_speed:=1.0（或 1.5）
roslaunch --port=11341 our_ipc_cf2_support cf2_experiment.launch scenario:=s3 group:=g11 cruise_speed:=1.0

# 一键成对消融对比（corridor / forest / forest_v1 / avoid）
bash /home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/scripts/demo_sim.sh corridor 11390

# 无头运行并自动退出 + 保存结果
roslaunch --port=11341 our_ipc_cf2_support cf2_experiment.launch \
  scenario:=s3 group:=g11 use_rviz:=false exit_after_reached:=true output_dir:=/tmp/cf2_s3_g11
```

### 2. 走廊场景（CTBR 闭环 + RViz）

终端 1（启动仿真器，默认 `use_bodyrate:=true`）：

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11341
roslaunch test_interface map_corridor.launch
```

终端 2（启动 `our-IPC`）：

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11341
roslaunch our_ipc our-ipc.launch
```

在 RViz 中使用 `3D Goal` 工具点击目标点即可开始飞行（默认 `ref_dis:=6` → 名义速度约 `3.0 m/s`，可通过 `ref_dis:=` 调节）。

### 3. 林地场景（CTBR 闭环 + RViz）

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

### 4. 随机/定制地图场景（内置 6 张 YAML 地图）

终端 1（也可换成 `open.yaml` / `forest_sparse_seed609.yaml` / `corridor_w10.yaml` 等）：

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

### 5. 突发障碍避障测试（默认开启地图侵入检测）

终端 1：

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11341
roslaunch our_ipc our-ipc_avoid.launch
```

终端 2（自动发布目标 `(10, 0, 1)` 并统计最小机-障距离）：

```bash
source /home/nan/planning/IPC_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:11341
roslaunch our_ipc fast_avoid.launch
```

### 6. 无 GUI 仿真与实飞启动

```bash
# 无头仿真（日志默认写入 ~/.ros/our_ipc_logs，可用 log_dir:= 覆盖）
source /home/nan/planning/IPC_ws/devel/setup.bash
roslaunch our_ipc our-ipc_headless.launch run_tag:=my_test log_dir:=/tmp/our_ipc_logs

# 实飞 MAVROS CTBR 模式
roslaunch our_ipc our-ipc_real.launch run_tag:=real_flight

# CF2.1 + Nokov + Crazyswarm CTBR 实飞（先用绝对路径 source env.sh，详见 docs/REAL_FLIGHT_GUIDE.md）
source /home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/scripts/env.sh
bash $(rospack find our_ipc_cf2_support)/ctbr_runtime/build_ctbr_runtime.sh
roslaunch our_ipc_cf2_support cf2_ground_check.launch                              # 拆桨地面预检
roslaunch our_ipc_cf2_support cf2_paper_flight.launch arm:=true obstacles:=mocap   # 正式实飞
```

运行 Python 单元测试：

```bash
source /home/nan/planning/IPC_ws/src/our-IPC/our_ipc_cf2_support/scripts/env.sh
python3 -m unittest discover -s $(rospack find our_ipc_cf2_support)/test -v
```

---

## 五、常用开关

可在 `roslaunch` 命令行直接覆盖核心模块参数，默认全部启用：

| 参数 | 默认值 | 说明 |
|---|---|---|
| `sfc_cache_enabled` | `true` | 事件触发 SFC 缓存复用开关 |
| `sfc_cache_map_check` | `false`（避障 `true`） | 点云侵入缓存走廊检测 |
| `tube_enabled` | `true` | $r_{\text{tube}}$ 安全管收缩与监控开关 |
| `tracking_feedback` | `true` | roll/pitch 姿态反馈 + 独立 yaw 反馈开关 |
| `tracking_protection` | `true` | 四点执行保护开关 |
| `use_bodyrate`（`uav_sim`） | `true` | `so3_quadrotor` CTBR 角速度内环桥开关 |
| `tube_conservative` | `false` | 推力残差驱动的在线保守化收缩开关 |
| `hover_esti` | `false`（实飞 `true`） | 推力模型在线估计开关 |

## 六、License

本项目核心包 `our_ipc` 采用 MIT License；`uav_sim/` 中各子包及其第三方开源组件保留各自原有许可声明。
