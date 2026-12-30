# uav_sim

四旋翼仿真环境，支持 **CTBR（Collective Thrust and Body Rate）** 角速度内环桥接、点云渲染与多种测试场景。

## 包含模块

- `quadrotor_msgs/`：无人机规划与控制消息定义
- `test_interface/`：仿真场景 launch 与配置文件（`map_corridor.launch`、`map_rc.launch`、`map_random.launch`、`simulator.launch`）
- `uav_simulator/`：
  - `so3_quadrotor/`：四旋翼动力学仿真节点（默认 `use_bodyrate:=true` 接收 `mavros_msgs/AttitudeTarget` CTBR 指令）
  - `so3_controller/`：SO(3) 控制器（当 `use_bodyrate:=false` 时启用）
  - `local_sensing/`：局部点云渲染节点 `pcl_render_node`
  - `map_generator/`：地图发布与随机森林/走廊地图生成节点
  - `odom_visualization/`、`mockamap/`、`depth_gene/`、`aros_util/`、`Utils/`
- `perfect_drone_sim/`：理想跟踪仿真器（配合突发障碍避障场景使用）
- `rviz_plugins/`：RViz 交互插件

## 编译与运行

在 catkin 工作空间根目录编译，并在新终端用绝对路径加载环境：

```bash
cd /home/nan/planning/IPC_ws
source /opt/ros/noetic/setup.bash
catkin_make
source /home/nan/planning/IPC_ws/devel/setup.bash
```

常用仿真场景（默认启用 CTBR 角速度内环桥接；若 `11311` 端口被 Gazebo 等占用，先 `export ROS_MASTER_URI=http://localhost:11341`）：

```bash
# 走廊场景
roslaunch test_interface map_corridor.launch use_bodyrate:=true

# 林地场景
roslaunch test_interface map_rc.launch use_bodyrate:=true

# 随机/定制地图场景（内置地图示例）
roslaunch test_interface map_random.launch \
  map_config:=$(rospack find our_ipc_cf2_support)/config/maps/forest_dense_seed609.yaml use_bodyrate:=true
# 或使用 map_generator 模板：
# map_config:=$(rospack find map_generator)/config/rrt_corridor.yaml
```

在 RViz 中使用 `3D Goal` / `G` 工具点击目标点即可指挥无人机飞行；与 `our-IPC` 规划控制节点联调的完整说明见 [docs/SIMULATION_GUIDE.md](../docs/SIMULATION_GUIDE.md)、[README.md](../README.md) 与 [OUR_IPC_GUIDE.md](../OUR_IPC_GUIDE.md)。
