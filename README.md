# ROS 2 自主移动机器人练习

用 ROS 2 Jazzy 和 Gazebo Harmonic 做一个室内小车仿真。**给小车一个还没扫到的终点，它会自己去探路，边走边补地图，找到路线后再到达终点。** 也可以加载保存的地图，在 RViz2 点选目标进行导航。项目已在 Ubuntu 24.04 / WSL2 中运行。

## 一次未知终点探索

这三张 RViz2 截图来自同一次 Gazebo 试跑。**紫点**是指定的终点，**橙色轮廓**是小车，**蓝线**是 Nav2 当前规划的路线。

| ① 出发前 | ② 探索中 | ③ 到达终点 |
| --- | --- | --- |
| ![默认终点落在灰色未知区域](docs/exploration/01-unknown.png) | ![小车沿临时路线探索，地图补出新区域](docs/exploration/02-exploring.png) | ![小车在更新后的地图上到达终点附近](docs/exploration/03-arrived.png) |
| 只给一次终点 `(2.8, 1.9)`，此时还没扫到。 | 小车自己选中途点，雷达扫到的新区域补进地图。 | 经过 6 个中途点后，Nav2 报告到达。 |

## 我实现的部分

- **雷达停车**：`scan_listener.py` 检查前方距离和消息更新时间，太近或超时就发零速度。
- **探索点选择**：`frontier.py` 找已知空地与未知区域的交界，`explore_to_goal.py` 选择能到的中途点，并在地图更新后重试最终目标。
- **复用的工具**：Gazebo 模拟小车和雷达，SLAM Toolbox 建图和定位，Nav2 规划路线并控制小车，RViz2 显示过程。

## 实测结果

- 两个 Python 节点收发速度，约 3 秒归零。仿真小车完成直走、倒车和原地转弯。
- 前方距离足够时放行，太近时发零速度。独立 ROS 2 消息测试中，雷达持续更新时，停止速度请求后约 1.60 秒输出归零。
- SLAM 地图在 RViz2 中可见，保存后能从文件重新加载。
- 导航日志确认多个不同目标到达。地图外目标失败已在练习中手动验收。
- 三次探索试跑分别经过 7 个、9 个和 6 个中途点，均到达 `(2.8, 1.9)`。地图外目标达到探索上限后会报告失败。
- 实车驱动、硬件急停和实车避障尚未验证。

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
- `explore_sim.launch.py`：启动实时建图和 Nav2，限制规划路线经过已知空地。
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

![RViz2 俯视图，显示保存的地图、小车轮廓和 Nav2 规划路线](docs/rviz-navigation.png)

蓝线是保存地图上的规划路线，橙色轮廓是小车。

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

## 边建图边向终点探索（练习扩展）

`explore_to_goal` 接收地图坐标中的目标点。如果 Nav2 还无法从已知空地规划到终点，就先去一个可达的探索点。探索点靠近已知区域与未知区域的边界，并与边界留出距离。每走完一段，节点等 SLAM 更新地图，再判断能否直接去终点。找到路线后，仍由 Nav2 控制小车。

与使用保存地图的演示分开运行。在每个 Ubuntu 终端加载同一组环境变量，避免两套仿真发到同一个时钟话题：

```bash
cd ~/ros2-amr-demo
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=42 GZ_PARTITION=amr_explore
```

第一终端构建并启动探索仿真：

```bash
colcon build --packages-select amr_practice
source install/setup.bash
ros2 launch ./explore_sim.launch.py
```

等导航终端显示 `Managed nodes are active` 后，在第二个终端（先执行上面的公共环境设置）运行：

```bash
source install/setup.bash
ros2 run amr_practice explore_to_goal --ros-args \
  -p use_sim_time:=true -p goal_x:=2.8 -p goal_y:=1.9
```

可另开同一环境的终端运行 `rviz2 -d rviz/navigation.rviz --ros-args -p use_sim_time:=true`，观察地图和路线。目标单位是米，起点附近大约是 `(0.0, 0.0)`。探索程序运行期间，由它负责选目标，RViz2 只用来观察。

- 看到 `Frontier 1` 说明正在先去一个探索点。
- 看到 `Final goal is now reachable` 说明更新后的地图上可以直接规划到终点。
- 看到 `Arrived at the final goal` 说明 Nav2 报告到达终点。
- 找不到路线或达到探索轮数上限时会报告原因。按 Ctrl+C 可请求取消当前任务。

探索启动清单关闭了 Nav2 穿越未知格子的选项，临时目标也需要先通过已知空地的路径检查。这个版本针对仿真练习。Gazebo 实测中，目标 `(2.8, 1.9)` 最初为未知，随后小车先探索再到达。三次试跑分别走了 7 个、9 个和 6 个探索点。目标设为地图外的 `(8.0, 8.0)` 且探索轮数上限为 1 时，节点报告达到上限并以失败结束。

## 许可证

本项目采用 [Apache-2.0](LICENSE)。仿真使用 Nav2 的 TurtleBot3 示例，仓库中的地图由该场景的雷达数据生成。ROS 2 模板测试保留了原始版权声明。
