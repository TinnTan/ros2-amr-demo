# ROS 2 自主移动机器人练习

用 ROS 2 Jazzy 和 Gazebo Harmonic 模拟室内小车，从 Python 速度控制和雷达避障做到 SLAM 建图与 Nav2 自主导航。已在 Ubuntu 24.04 / WSL2 中运行。

![RViz2 俯视图，显示保存的地图、小车轮廓和 Nav2 规划路线](docs/rviz-navigation.png)

图中蓝线是 Nav2 在保存的地图上实际算出的路线，橙色轮廓和坐标轴标出小车位置与朝向。

## 从新环境开始

在 Ubuntu 24.04（也可用 WSL2）按 [ROS 2 Jazzy 官方安装指南](https://repo.test.ros2.org/en/jazzy/Installation/Ubuntu-Install-Debs.html) 配置软件源并安装 Jazzy。以下命令在 Ubuntu 终端运行：

```bash
sudo apt update
sudo apt install git ros-dev-tools ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
  ros-jazzy-nav2-minimal-tb3-sim ros-jazzy-slam-toolbox ros-jazzy-rviz2
cd ~
git clone https://github.com/TinnTan/ros2-amr-demo.git
cd ros2-amr-demo
source /opt/ros/jazzy/setup.bash
```

在第一次使用 `rosdep` 的机器上先执行 `sudo rosdep init`（已有配置可跳过），然后在仓库根目录执行：

```bash
rosdep update
rosdep install --from-paths src --ignore-src --rosdistro jazzy -y
```

`rosdep` 根据 `package.xml` 安装依赖。每个新终端先执行 `source /opt/ros/jazzy/setup.bash`。要用 `ros2 run` 运行本项目的接收端，再在仓库根目录执行 `source install/setup.bash`。

## 文件

- `src/amr_practice/amr_practice/hello_node.py`：发布速度请求，约 3 秒后归零。
- `src/amr_practice/amr_practice/listener.py`：接收速度并打印。
- `src/amr_practice/amr_practice/scan_listener.py`：检查前方雷达距离和消息是否超时，再向小车发速度。
- `both.launch.py`：在同一个终端启动速度发送和打印示例。
- `rviz/navigation.rviz`：同时显示地图、规划路线和小车位置。
- `maps/sandbox.yaml` 与 `maps/sandbox.pgm`：保存的仿真地图，两个文件需放在一起。

## 构建并运行收发练习

需要 ROS 2 Jazzy、colcon，以及 `rclpy`、`geometry_msgs`、`sensor_msgs`。将仓库克隆到 Ubuntu 的 Linux 文件系统，在仓库根目录运行：

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-select amr_practice
source install/setup.bash
ros2 launch ./both.launch.py
```

接收端先打印非零速度，随后打印零速度。用 Ctrl+C 退出。修改通过 `ros2 run` 启动的接收端后，需要重新构建才能更新 `install/` 里的版本。

## 仿真避障与建图

还需要 Nav2、`nav2_minimal_tb3_sim`、Gazebo、SLAM Toolbox 和 RViz2。在已加载 Jazzy 的终端启动一套仿真：

```bash
ros2 launch nav2_bringup tb3_simulation_launch.py \
  headless:=True use_rviz:=False autostart:=False
```

在另一个加载了 Jazzy 的终端，从仓库根目录运行：

```bash
python3 src/amr_practice/amr_practice/scan_listener.py
```

`hello_node` → `/practice_cmd_vel` → 避障节点（同时读 `/scan`）→ `/cmd_vel` → Gazebo 底盘。前方不足 0.5 米、无有效距离、雷达超过 0.5 秒没更新或速度请求超过 1.5 秒没更新时，避障节点发零速度。保持导航未启用，让避障节点独自发最终速度。测试时可在另一个终端运行 `python3 src/amr_practice/amr_practice/hello_node.py`。

建图时另开终端执行 `ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true`。在 RViz2 中将 Fixed Frame 设置为 `map`，添加 Map 显示，话题选 `/map`，Durability Policy 选 Transient Local。地图存档可用 `ros2 run nav2_map_server map_saver_cli -f <新路径> --fmt pgm`。

## 用保存的地图导航

先停止旧仿真、SLAM 和练习速度程序，再从仓库根目录启动：

```bash
ros2 launch nav2_bringup tb3_simulation_launch.py \
  map:="$(pwd)/maps/sandbox.yaml" slam:=False headless:=True \
  use_rviz:=False autostart:=False use_composition:=False
```

另开一个已加载 Jazzy 的终端，启用地图和定位：

```bash
ros2 service call /lifecycle_manager_localization/manage_nodes \
  nav2_msgs/srv/ManageLifecycleNodes '{command: 0}'
```

在仓库根目录运行 `rviz2 -d rviz/navigation.rviz --ros-args -p use_sim_time:=true`。用 **2D Pose Estimate** 给出小车的初始位置和车头朝向。本仓库保存的沙盒地图中，重新出生的小车可从地图坐标约 `(0.0, 0.0)`、沿 `+x`（朝向约 `0°`）开始估计。用 `ros2 run tf2_ros tf2_echo map base_link` 能读到小车位置后，再启用导航：

```bash
ros2 service call /lifecycle_manager_navigation/manage_nodes \
  nav2_msgs/srv/ManageLifecycleNodes '{command: 0}'
```

在 RViz2 用 **2D Goal Pose** 选择目标，也可以从终端发送一个精确的测试目标。试跑通过的第一个目标是 `(0.65, 0.00)`，车头最终朝 `+x`：

```bash
ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose \
  '{pose: {header: {frame_id: map}, pose: {position: {x: 0.65, y: 0.0}, orientation: {w: 1.0}}}}'
```

- **能到达**：终端显示 `SUCCEEDED`，导航日志显示 `Goal succeeded`。另一个实测到达的目标是 `(3.14, 1.95)`。第一个目标实测停在约 `(0.44, -0.01)`，与目标相差约 0.21 米，在当时设置的 0.25 米容许误差内。
- **走不到**：把命令中的目标改为地图外的 `(8.0, 8.0)`。等待规划器重试结束，终端应显示 `ABORTED`，即导航终止。
- **地图突然清空**：若 RViz2 日志提示时间倒退，用 `ros2 topic info /clock` 检查是否误开了两套仿真。保留一套后，重新确认地图已收到、初始定位已建立，再发目标。

## 已验证

- 两个 Python 节点收发速度，约 3 秒归零。仿真小车完成直走、倒车和原地转弯。
- 前方距离足够时放行，太近时发零速度。独立 ROS 2 消息测试中，雷达持续更新时，停止速度请求后约 1.60 秒输出归零。
- SLAM 地图在 RViz2 中可见，保存后能从文件重新加载。
- 导航日志确认多个不同目标到达。地图外目标失败已在练习中手动验收。
- 实车驱动、硬件急停和实车避障尚未验证。

## 许可证

本项目采用 [Apache-2.0](LICENSE)。仿真使用 Nav2 的 TurtleBot3 示例，仓库中的地图由该场景的雷达数据生成。ROS 2 模板测试保留了原始版权声明。
