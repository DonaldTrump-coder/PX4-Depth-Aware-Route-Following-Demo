# PX4 Depth-Aware Route-Following Demo

A simulation demonstration that combines PX4 SITL, Gazebo Sim, ROS 2, a route planner, and a depth-camera point cloud.

## Project Layout

```text
.
├── control/
│   ├── px4_route_controller.py   # PX4 Offboard route and obstacle-bypass controller
│   ├── cloud_preview.py           # Streams point-cloud and vehicle-position preview data
│   └── README.md                  # Additional controller notes and parameters
├── web/
│   ├── route_server.py            # Web server and controller process launcher
│   └── route_planner.html         # Browser route-planning and telemetry UI
├── PX4-Autopilot/                 # PX4 source tree and Gazebo simulation assets
└── run_demo.sh                    # Loads ROS environments and starts the web server
```

## Requirements

- Ubuntu 22.04
- PX4-Autopilot built for Gazebo Sim (`gz_x500_depth`).
- ROS 2 Humble.
- A ROS 2 workspace at `~/ros2_px4_ws` containing a `px4_msgs` build compatible with this PX4 checkout.
- The Micro XRCE-DDS Agent executable (`MicroXRCEAgent`).
- Gazebo Sim and the ROS-Gazebo bridge needed to publish `/depth_camera/points` as `sensor_msgs/msg/PointCloud2`.
- Python 3 with the ROS 2 Python packages installed by the ROS distribution.

The demo does not install these dependencies. Set up PX4, ROS 2, `px4_msgs`, and the Micro XRCE-DDS Agent before following the run steps.

## Environment Configuration

By default, `run_demo.sh` expects:

```text
ROS setup:         /opt/ros/humble/setup.bash
ROS workspace:     ~/ros2_px4_ws/install/setup.bash
Python executable: /usr/bin/python3
```

Override these paths when your installation differs:

```bash
export ROS_SETUP=/path/to/ros/setup.bash
export ROS_WS_SETUP=/path/to/ros2_px4_ws/install/setup.bash
export PYTHON_BIN=/path/to/python3
```

The web server listens on `0.0.0.0:8000` by default. Set `PORT` to use a different port. If PX4's local-position origin does not match Gazebo world `(0, 0)`, configure the corresponding Gazebo world coordinates:

```bash
export PX4_ORIGIN_X=0
export PX4_ORIGIN_Y=0
```

These origin values are passed to both the live position preview and flight controller.

## Build PX4 SITL

If the PX4 target has not been built yet:

```bash
cd ~/gpufree-data/px4demo/PX4-Autopilot
make px4_sitl gz_x500_depth
```

The example world is `walls`. Start PX4 and Gazebo in the first terminal:

```bash
cd ~/gpufree-data/px4demo/PX4-Autopilot
PX4_GZ_WORLD=walls make px4_sitl gz_x500_depth
```

If PX4 SITL and Gazebo are already running, do not start a second instance.

## Run the Demo

Use three terminals. Keep each process running while using the demo.

### 1. PX4 SITL and Gazebo

Start the `x500_depth` simulation as described above. Wait until PX4 has started and Gazebo reports that the world is ready.

### 2. Micro XRCE-DDS Agent

In a second terminal:

```bash
MicroXRCEAgent udp4 -p 8888
```

PX4's uXRCE-DDS client must connect to this agent. The PX4 shell command `uxrce_dds_client status` should report that it is running and connected.

### 3. Web Console and Point-Cloud Preview

In a third terminal:

```bash
cd ~/gpufree-data/px4demo
chmod +x run_demo.sh
./run_demo.sh
```

The script sources the ROS 2 and workspace setup files, then starts `web/route_server.py`. The server also launches `control/cloud_preview.py`. Open this page locally:

```text
http://127.0.0.1:8000/web/route_planner.html
```

For a remote server, forward TCP port `8000` to your local machine and open the forwarded local URL. The service binds to all server interfaces; expose it only through a trusted network or an authenticated reverse proxy.

## Plan and Start a Flight

1. Confirm that the map and live vehicle position appear in the browser.
2. Click the map to add the destination and any intermediate route points. The start point is taken from the current PX4 position.
3. Inspect the straight-line route and live point-cloud preview.
4. Select **Confirm and Lock Route** (currently labeled `确认并锁定航线` in the UI). The route cannot be edited during the flight.
5. Select **Take Off and Execute Route** (currently labeled `起飞并执行航线`) to start the controller. This action explicitly enables Offboard control and arming.
6. Watch the browser status and the PX4/Gazebo terminal. After landing is confirmed, the web console returns to its route-planning state.

Do not click the flight-start button until the route, coordinate alignment, depth data, and PX4 preflight state have been checked.

## Verify ROS 2 Topics

In a terminal with both ROS environments sourced:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_px4_ws/install/setup.bash

ros2 topic list | grep -E '^/depth_camera/points$|^/fmu/out/'
ros2 topic hz /depth_camera/points
ros2 topic hz /fmu/out/vehicle_local_position_v1
ros2 topic hz /fmu/out/vehicle_status_v5
```

The point-cloud topic should publish continuously. The PX4 output topics should also be present and updating before flight. Check the point-cloud message type with:

```bash
ros2 topic type /depth_camera/points
```

It should be `sensor_msgs/msg/PointCloud2`.

## Controller Behavior

The controller publishes `OffboardControlMode` and `TrajectorySetpoint` messages. It uses position and yaw setpoints; PX4 handles the lower-level attitude and motor control.

During route following, the controller checks the line from the current position to the final destination against obstacle points from the latest visible cloud. If that segment lacks the configured clearance, it estimates a local obstacle-plane direction, retreats 1 m along the route direction, aligns to the estimated plane normal, and translates right by the configured lateral step while holding that heading. It then checks the route to the destination again using the latest cloud. This local maneuver can repeat as new obstacles become visible.

The planner uses only currently visible point-cloud data. It does not build a global 3D map, search globally around obstacles, or guarantee a collision-free route in arbitrary environments. In particular, the fixed rightward bypass can be unsuitable for corners, concave obstacles, narrow passages, or obstacles outside the camera's field of view.

The controller requests PX4 automatic landing if the depth cloud times out or cannot be decoded, the attitude data becomes stale, PX4 leaves Offboard or disarms during flight, or the destination is reached. If PX4 rejects Offboard or arming, the controller reports a blocked start and does not advance the route.

## Run the Controller Without the Web UI

With PX4, the agent, and ROS 2 topics running, save a route in `web/route.json`, source both ROS environments, and run:

```bash
cd ~/gpufree-data/px4demo
source /opt/ros/humble/setup.bash
source ~/ros2_px4_ws/install/setup.bash
/usr/bin/python3 control/px4_route_controller.py \
  --route web/route.json \
  --arm
```

The route file must contain at least a start and destination in Gazebo world ENU coordinates. The controller converts them to PX4 local NED coordinates. Its default local-origin mapping assumes Gazebo world `(0, 0)` corresponds to the PX4 local origin.

## Useful Controller Options

Options can be passed directly to `control/px4_route_controller.py`. The web server starts the controller with its defaults plus the route, arming, telemetry URL, and origin settings. To change web-started controller defaults, edit the controller launch arguments in `web/route_server.py`.

| Option | Default | Purpose |
| --- | ---: | --- |
| `--altitude` | `2.0` m | Target height above the configured takeoff reference |
| `--speed` | `0.5` m/s | Maximum rate at which the position setpoint advances |
| `--cloud-topic` | `/depth_camera/points` | ROS 2 point-cloud input |
| `--forward-axis` | `x` | Point-cloud axis used as camera forward |
| `--forward-sign` | `1.0` | Direction sign for the configured forward axis |
| `--lookahead-distance` | `2.0` m | Maximum forward distance considered for obstacles |
| `--vehicle-radius` | `0.35` m | Horizontal vehicle radius used for clearance |
| `--safety-margin` | `0.35` m | Additional horizontal obstacle clearance |
| `--lateral-step` | `1.0` m | Preset rightward bypass distance |
| `--sample-step` | `4` | For organized clouds, use every fourth row and every column for controller processing |
| `--cloud-timeout` | `1.5` s | Cloud age that triggers an automatic landing request in route phase |
| `--attitude-timeout` | `2.0` s | Attitude age that is treated as stale |
| `--arm-timeout` | `10.0` s | Wait time for PX4 Offboard and armed confirmation |
| `--origin-x`, `--origin-y` | `0.0` | Gazebo world coordinates of the PX4 local-position origin |

Run `python3 control/px4_route_controller.py --help` to see all options.

## Troubleshooting

- **The page says it is waiting for PX4 or the point cloud:** source the same ROS 2 and `px4_msgs` workspace used by the demo, confirm `MicroXRCEAgent` is running, and check the topic rates above.
- **`ros2 topic type /depth_camera/points` is missing or wrong:** start or repair the Gazebo-to-ROS bridge so it publishes `sensor_msgs/msg/PointCloud2` on the configured topic.
- **The route start does not match the vehicle:** wait for fresh PX4 local-position telemetry and verify `PX4_ORIGIN_X` and `PX4_ORIGIN_Y`.
- **Offboard or arming is rejected:** inspect PX4 preflight output and `commander check`. The controller does not bypass PX4 arming checks.
- **The cloud is decoded but obstacles appear in the wrong direction:** verify the message frame and adjust `--forward-axis`, `--forward-sign`, and camera offsets.
- **The web page is unreachable remotely:** make sure TCP port `8000` is forwarded to the server and that the browser is using the forwarded local address.

Pressing `Ctrl+C` in the controller or terminating the process stops its Offboard setpoint stream. PX4 then applies its configured Offboard-loss failsafe behavior. Check that behavior in SITL before running a flight.
