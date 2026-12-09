# PX4 航线与深度停止演示

这版是 PX4 SITL 演示：网页左侧读取 Gazebo `walls.sdf` 并绘制 ENU 航线，右侧实时显示 ROS 2 深度点云俯视投影。确认路线会保存并锁定路线；之后地图点位、撤销、清空和重置都不可用。点击“起飞并执行航线”后，网页服务启动 ROS 2 控制节点，路线在本次会话中不能再次修改。

网页中的直线航线是全局路线。控制器将其换算为 PX4 NED 坐标，并按 `VehicleAttitude` 将当前深度点云转换到 NED。规划时检查当前位置到最终航点的线段净空；净空不足就估计当前局部障碍平面，依次执行后退、转向法线和固定距离右移。右移完成后用最新点云再次检查通往最终航点的路径，仍受阻就重复绕行。航线飞行期间也会定期复查通往终点的路径，发现受阻便重新绕行。算法只使用当前可见点云，未知遮挡区域会随着无人机移动逐步进入视野并继续处理。

控制器先预发送当前位置 setpoint，再请求 Offboard 和解锁；收到 PX4 确认后先爬升，再开始局部规划。航线目标前会转向目标方向。遇阻后先保持触发时的机头朝向，正对前方、不掉头地沿航线反方向后退 1 m；到达退避点后再转向局部障碍平面朝向无人机一侧的法线，随后保持该朝向完成右移，不再按横移方向转头。每次拟合局部平面并确定右绕或后退目标后，会持续执行该局部动作直至到达目标，不因后续点云帧变化而中途改向；到点后再用最新点云重新规划。右移步净空不足时，控制器沿当前全局航线反方向退 1 m；后退路线不再用前向点云做净空判定，因为前向相机不能观测机后区域。到达退避目标后会先转向已保存的局部平面法线，再完成预设右移步，即使退后后点云暂时看不到原障碍也不会取消。点云超时、点云解码失败或姿态数据过期仍请求 PX4 自动降落；到达终点也会自动降落。PX4 拒绝解锁或未在等待时间内确认 Offboard/解锁时，航线不会启动。

代码只适用于当前 PX4 SITL 配置。请先用空旷路线检查坐标方向和起飞高度，再试墙体路线。网页确认路线不会自动启动飞行；`--arm` 是实际切换 Offboard 并解锁的显式开关。

## 服务器运行

以下命令在 Linux 服务器上执行，假设项目目录为 `~/gpufree-data/px4demo`。

1. 启动 PX4 Gazebo `x500_depth` 仿真，并确保 Gazebo 深度点云已桥接到 ROS 2：

   ```bash
   cd ~/gpufree-data/px4demo/PX4-Autopilot
   PX4_GZ_WORLD=walls make px4_sitl gz_x500_depth
   ```

   如果仿真已经运行，不要重复启动。另一个终端运行 `MicroXRCEAgent udp4 -p 8888`。如果深度点云还没有桥接，在 ROS 2 环境中启动对应的 `ros_gz_bridge`，确认 ROS 2 中 `/depth_camera/points` 持续有数据。当前 OakD-Lite 深度相机为 320×240、30 Hz；修改分辨率后需重启 Gazebo 才会生效。

2. 在项目根目录用统一脚本启动网页控制台：

   ```bash
   cd ~/gpufree-data/px4demo
   chmod +x run_demo.sh
   ./run_demo.sh
   ```

   脚本会加载 `/opt/ros/humble` 和 `~/ros2_px4_ws/install`，并用 `/usr/bin/python3` 启动网页服务。若系统路径不同，可在启动前设置 `ROS_SETUP`、`ROS_WS_SETUP` 或 `PYTHON_BIN`。映射/转发 TCP 8000 后，打开 `http://服务器地址:8000/web/route_planner.html`。页面左侧点选起点、终点和中间点，右侧查看实时点云；确认路线不穿墙后点“确认并锁定航线”，再点“起飞并执行航线”。第二个按钮会启动控制节点并实际请求解锁。

3. 起飞前确认 ROS 2 能收到 PX4 位置、状态和点云：

   ```bash
   source /opt/ros/humble/setup.bash
   source ~/ros2_px4_ws/install/setup.bash
   ros2 topic hz /fmu/out/vehicle_local_position_v1
   ros2 topic hz /fmu/out/vehicle_status_v5
   ros2 topic hz /depth_camera/points
   ```

   三条话题都应持续更新。查看点云 frame：

   ```bash
   ros2 topic echo --once /depth_camera/points --field header
   ```

页面点云视图使用相机前向距离为横轴、横向坐标为纵轴。默认按 `camera_link` 的 `+X` 为前方。如果 ROS 2 点云 frame 使用光学坐标（`+Z` 朝前），控制器启动参数要改为 `--forward-axis z`；方向相反时加 `--forward-sign -1`。统一脚本下由网页启动控制器，如需调整参数，在 `web/route_server.py` 的控制器启动参数中追加对应选项。

## 单独运行控制器

如果不通过网页启动，也可以保存 `web/route.json` 后在已 source ROS 的终端手动运行：

   ```bash
   cd ~/gpufree-data/px4demo
   source /opt/ros/humble/setup.bash
   source ~/ros2_px4_ws/install/setup.bash
   /usr/bin/python3 control/px4_route_controller.py --route web/route.json --arm
   ```

   PX4 局部 NED 原点默认对应 Gazebo 世界 `(0, 0)`。如果 EKF 启动点对应地图中的其他坐标，设置 `--origin-x`、`--origin-y`。例如局部原点位于 Gazebo `(2, -1)`：

   ```bash
   /usr/bin/python3 control/px4_route_controller.py --route web/route.json --arm --origin-x 2 --origin-y -1
   ```

## 参数

- `--altitude 2.0`：离起飞点的目标高度，单位 m。
- `--speed 0.5`：航点 setpoint 的最大推进速度，单位 m/s。
- `--yaw-tolerance 0.12`：开始平移前允许的最大航向误差，单位 rad。
- `--lookahead-distance 2.0`：深度点云的前方检测距离，单位 m。
- `--lateral-step 1.0`：根据当前局部障碍平面确定右侧切向；全局路线遇阻后先沿路线反向退 1 米，再完成预设的 1 米右移。退后时即使点云不再看到原障碍，也会执行该右移；完成后依据最新点云检查当前位置到最终航点的路径。若仍受阻，就重复后退、正对法线和右移，直到终点方向净空足够，再继续前往最终航点。
- `--vehicle-radius 0.35`、`--safety-margin 0.35`：水平机体半径与额外避障净空，单位 m。
- `--plan-period 0.05`：局部规划检查周期，单位 s，最高 20 Hz；已选定的横移或后退目标会执行到位后再重规划。
- `--cloud-timeout 1.5`：航线阶段超过 1.5 秒未收到点云后请求自动降落。
- `--attitude-timeout 2.0`：PX4 姿态消息超过此秒数未更新时视为过期，并请求自动降落。
- `--arm-timeout 10.0`：请求 Offboard/解锁后，等待 PX4 状态确认的最长时间；超时后保持起始位置并停止航线。
- `--telemetry-url`：可选的网页服务遥测入口，由统一启动流程自动设置；手动运行时省略则不推送网页点云视图。
- `--half-height 0.8`：参与水平规划的点云高度带半高，单位 m。
- `--camera-offset-forward 0.13233`、`--camera-offset-right 0.0`、`--camera-offset-down -0.26078`：深度相机相对机体中心的 FRD 安装偏移，单位 m。
- `--forward-axis x|y|z` 和 `--forward-sign -1|1`：点云前向轴和方向。
- `--sample-step 4`：组织点云使用相机完整水平视野的所有列，每隔 4 行采样；网页深度图显示当前相机输出的完整深度帧（320×240）。

局部规划只使用当前可见点云，遮挡后方的区域未知；遇到凹形或过窄障碍时可能原地等待。它不做全局地图搜索，也不保证复杂障碍场景下必然到达终点。按 `Ctrl+C` 会停止 Offboard 心跳，PX4 随后按自身 Offboard 丢失 failsafe 参数处理；请事先确认仿真中的 failsafe 行为。
