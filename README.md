# DiffBot SLAM and Navigation

A differential-drive mobile robot simulation for **ROS 2 Humble** and **Gazebo Fortress (Ignition)**. The package integrates wheel control, simulated LiDAR and IMU, EKF sensor fusion, and online 2D SLAM. An optional Nav2 extension enables autonomous path planning and obstacle avoidance.

## Features

- URDF/Xacro robot with two driven wheels and a caster.
- `ros2_control` differential drive controller and joint state broadcaster.
- 360-sample LiDAR at 10 Hz and IMU at 50 Hz.
- Extended Kalman Filter (EKF) using wheel odometry and IMU yaw rate.
- SLAM Toolbox with scan matching, loop closure and 5 cm map resolution.
- Optional Nav2 navigation using A* and DWB.

## Package structure

```text
diffbot_slam/
├── config/
│   ├── controllers.yaml
│   ├── ekf.yaml
│   ├── slam.yaml
│   └── nav2.yaml              # Optional navigation extension
├── launch/
│   └── bringup.launch.py
├── urdf/
│   └── diffbot.urdf.xacro
├── worlds/
│   ├── room.sdf
│   └── navigation_test.sdf    # Optional robustness test world
├── maps/                      # Created when saving maps
├── CMakeLists.txt
├── package.xml
└── README.md
```

## System architecture

```text
Gazebo -> LiDAR /scan ---------------------> SLAM Toolbox -> /map
       -> IMU /imu/data ------> EKF -------> TF: odom -> base_link
       -> Wheel odometry -----> EKF

/map + /scan + TF -> Nav2 costmaps -> A* -> DWB -> velocity commands
                                                    |
                                                    v
                                       Differential drive controller
```

The controller publishes raw wheel odometry but does not broadcast odometry TF (`enable_odom_tf: false`). The EKF owns that transformation, avoiding duplicate TF publishers.

| TF relationship | Publisher |
| --- | --- |
| `map -> odom` | SLAM Toolbox |
| `odom -> base_link` | EKF |
| `base_link -> laser_link`, `imu_link`, wheels | Robot State Publisher |

## Installation

Requirements: Ubuntu 22.04, ROS 2 Humble, Gazebo Fortress, and a configured ROS workspace.

Place the package in `~/ROS2/src/diffbot_slam`, then run:

```bash
source /opt/ros/humble/setup.bash
sudo apt update
cd ~/ROS2
rosdep install --from-paths src/diffbot_slam --ignore-src -r -y
sudo apt install ros-humble-teleop-twist-keyboard ros-humble-rviz2 ros-humble-nav2-map-server
colcon build --packages-select diffbot_slam --symlink-install
source install/setup.bash
```

## Run SLAM

```bash
ros2 launch diffbot_slam bringup.launch.py
```

In a second terminal (source the workspace first):

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=/diff_drive_controller/cmd_vel_unstamped
```

Open `rviz2` if it is not already launched. Set the Fixed Frame to `map` and add Map (`/map`), LaserScan (`/scan`), RobotModel, TF and Odometry (`/odometry/filtered`). Drive around the environment to build the map. SLAM starts a fresh map each session unless configured to reload a serialized pose graph.

## Main ROS interfaces

| Topic | Type / purpose |
| --- | --- |
| `/scan` | LaserScan |
| `/imu/data` | Imu |
| `/diff_drive_controller/odom` | Raw Odometry |
| `/odometry/filtered` | EKF Odometry |
| `/diff_drive_controller/cmd_vel_unstamped` | Twist velocity command |
| `/joint_states` | JointState |
| `/map` | OccupancyGrid |
| `/tf`, `/tf_static` | Transformations |
| `/clock` | Simulation time |

## Optional: Nav2 path planning

Install Nav2:

```bash
sudo apt install ros-humble-navigation2 ros-humble-nav2-bringup
```

The navigation extension discussed for this project requires a complete `config/nav2.yaml` and an updated launch file including `nav2_bringup/launch/navigation_launch.py`. Start from the Humble default configuration and adapt the robot frames, footprint, filtered odometry topic, LiDAR topic and velocity limits. Set the NavFn planner plugin to `nav2_navfn_planner/NavfnPlanner` and `use_astar: true`; retain the DWB controller configuration. Connect the final Nav2 Twist output to `/diff_drive_controller/cmd_vel_unstamped`.

Use the Nav2 Goal tool in RViz after mapping a reachable area. Stop teleoperation before autonomous navigation. A* generates the global path; DWB follows it using local obstacle information. AMCL is not required while online SLAM is running.

## Save a map

While SLAM is running:

```bash
cd ~/ROS2/src/diffbot_slam
mkdir -p maps
ros2 run nav2_map_server map_saver_cli -f maps/room
```

This produces `room.yaml` and `room.pgm`. For saved-map navigation, use Map Server and AMCL instead of online SLAM; do not run competing `map -> odom` broadcasters.

## Optional: navigation robustness world

Place `navigation_test.sdf` in `worlds/`, change the world path in the launch file, and rebuild. Test independently with `ign gazebo -r worlds/navigation_test.sdf` from the source package directory. The test environment is designed around long corridors, symmetric areas, moving obstacles, narrow passages and varying floor appearances/friction. Actual dynamic obstacle and friction behavior should be verified in Fortress.

## Troubleshooting

| Symptom | Check / fix |
| --- | --- |
| Controller YAML cannot open | In Xacro use `<parameters>$(find diffbot_slam)/config/controllers.yaml</parameters>`. Rebuild and source. |
| Controller loading fails | Run `ros2 control list_controllers`; check for duplicate controller managers or leftover Gazebo processes. |
| Robot spawner requests world names repeatedly | Run `ign service -l`; verify the installed SDF exists and loads independently. |
| Map missing or message filter queue full | Check `ros2 run tf2_ros tf2_echo odom base_link`, `/scan` and its header frame. Ensure the scan frame exists in TF and simulation time is consistent. |
| Incorrect LiDAR frame | Match `<ignition_frame_id>laser_link</ignition_frame_id>` to the actual URDF link. |
| DDS sequence size exceeds remaining buffer | Investigate conflicting publishers or DDS compatibility. For isolation, stop existing nodes and set `ROS_DOMAIN_ID=42` consistently in all terminals before relaunching. |

## Scope and validation

The original package archive contains the SLAM bringup, robot description, controller/EKF/SLAM configuration and `room.sdf`. Nav2, saved maps and the robustness world are later extensions and are not included in that original archive. This README documents both the original package and the intended extensions; the current locally modified package and runtime behavior have not been verified here.
