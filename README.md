# AHSC USV - Autonomous Hydrographic Survey Craft

ROS2 Jazzy workspace for an autonomous surface vessel (USV) designed for hydrographic survey operations.

## System Architecture

```
┌─────────────────────────────────────────────────────────────────┐
│                    OPERATOR STATION (Shore)                      │
│  Mission Planning | Real-time Monitoring | Data Visualization  │
└───────────────────────────┬─────────────────────────────────────┘
                            │ Radio/Cellular Link
┌───────────────────────────┴─────────────────────────────────────┐
│                    USV ONBOARD SYSTEMS                           │
├─────────────────────────────────────────────────────────────────┤
│  SENSORS                                                        │
│  ├── GPS-RTK (10 Hz) - Position                                 │
│  ├── IMU (100 Hz) - Orientation                                 │
│  ├── DVL (5 Hz) - Velocity/Altitude                             │
│  ├── MBES (512 beams) - Multibeam Sonar                         │
│  ├── LiDAR - Obstacle Detection                                 │
│  └── Camera - Visual Identification                              │
├─────────────────────────────────────────────────────────────────┤
│  PROCESSING (3-Tier)                                            │
│  ├── TIER 1: MOOS-IVP - Mission Management                      │
│  ├── TIER 2: ROS2 - Navigation & Control                        │
│  └── TIER 3: CUDA - Bathymetric Acceleration                    │
├─────────────────────────────────────────────────────────────────┤
│  CONTROL                                                         │
│  └── Thrusters, Power Management, Data Storage                  │
└─────────────────────────────────────────────────────────────────┘
```

## Packages

| Package | Description |
|---------|-------------|
| `usv_msgs` | Custom message types (MBESPing, DVLData, BathymetricGrid, etc.) |
| `usv_description` | URDF model with all sensors |
| `usv_gazebo` | Gazebo Sim world and launch files |
| `usv_navigation` | EKF sensor fusion and Nav2 configuration |
| `usv_control` | Thruster PID controller and survey pattern generator |
| `usv_sensors` | Simulated MBES, DVL, MRU, SVP |
| `usv_bathymetry` | CUDA-accelerated bathymetric processing pipeline |
| `usv_safety` | Safety monitoring and power management |
| `usv_obstacle` | Obstacle detection with COLREGS-based avoidance |
| `moos_bridge` | MOOS-IVP integration for mission management |

## Requirements

- Ubuntu 24.04
- ROS2 Jazzy
- Gazebo Sim (gz-sim8)
- CUDA 12.x (optional, for GPU acceleration)
- PCL 1.14

## Installation

```bash
# Create workspace
mkdir -p ~/ahsc_usv_ws/src
cd ~/ahsc_usv_ws/src
git clone https://github.com/Amandeep-Tridel/AHSC-Code.git .

# Install dependencies
sudo apt update
sudo apt install -y \
  ros-jazzy-nav2-bringup \
  ros-jazzy-robot-localization \
  ros-jazzy-pcl-ros \
  ros-jazzy-pcl-conversions \
  ros-jazzy-ros-gz \
  ros-jazzy-gz-ros2-control \
  libpcl-dev \
  libeigen3-dev

# Build
cd ~/ahsc_usv_ws
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install

# Source
source install/setup.bash
```

## Usage

```bash
# Launch simulation with all nodes
ros2 launch usv_gazebo bringup.launch.py

# Launch just the simulation
ros2 launch usv_gazebo usv_gazebo.launch.py

# Launch nodes without simulation
ros2 launch usv_gazebo bringup.launch.py use_sim_time:=false
```

## Topics

| Topic | Type | Description |
|-------|------|-------------|
| `/usv/sensors/mbes` | `usv_msgs/MBESPing` | Multibeam sonar pings |
| `/usv/sensors/dvl` | `usv_msgs/DVLData` | DVL velocity/altitude |
| `/usv/sensors/mru` | `usv_msgs/MRUData` | Motion reference unit |
| `/usv/sensors/svp` | `usv_msgs/SVPData` | Sound velocity profile |
| `/usv/bathymetry/pointcloud` | `sensor_msgs/PointCloud2` | Processed bathymetry |
| `/usv/bathymetry/grid` | `usv_msgs/BathymetricGrid` | Gridded depths |
| `/usv/navigation/odometry` | `nav_msgs/Odometry` | Fused navigation pose |
| `/usv/mission/survey_path` | `nav_msgs/Path` | Survey pattern waypoints |
| `/usv/mission/status` | `usv_msgs/MissionStatus` | Mission state |
| `/usv/control/cmd_vel` | `geometry_msgs/TwistStamped` | Velocity commands |
| `/usv/control/thrusters` | `std_msgs/Float32MultiArray` | Thruster forces |
| `/usv/safety/obstacles` | `usv_msgs/ObstacleArray` | Detected obstacles |
| `/usv/safety/emergency` | `std_msgs/Bool` | Emergency stop |
| `/usv/system/battery` | `usv_msgs/BatteryStatus` | Battery status |
| `/usv/power/mode` | `std_msgs/String` | Power mode |

## Bathymetric Processing Pipeline

```
Raw MBES Data (512 beams @ 5 Hz)
    │
    ├──► Step 1: Beam Forming (CUDA)
    │
    ├──► Step 2: Motion Compensation (CUDA)
    │
    ├──► Step 3: SVP Ray Tracing (CUDA)
    │
    ├──► Step 4: Georeferencing
    │
    └──► Step 5: Outlier Filtering (CUDA)
           │
           ├──► Point Cloud Output
           └──► Real-Time Grid (CUDA CUBE)
```

## Safety Features & Demonstrations

- **Collision Avoidance** - CPA/TCPA calculation with robust COLREGS compliance via low-aggressiveness PID steering for gentle, sweeping evasion arcs.
- **Survey Path Adherence** - `survey_controller` features calibrated angular rate tracking for perfectly broad U-turns at waypoint boundaries.
- **Geofence Monitoring** - Boundary, depth, and traffic zone violations.
- **Battery Management** - Auto power mode switching based on SoC.
- **Emergency Stop** - Immediate thruster shutdown on critical events.
- **Lost Comms** - Autonomous return-to-base or station-keep behavior.

### Visualizations
*(Insert screenshots of the USV performing survey turns and evading obstacles here)*
> `![Survey Loop Sweeping](screenshots/survey_loop.png)`
> `![Obstacle Evasion](screenshots/evasion.png)`

## Configuration

Key parameters can be adjusted in:

- `usv_navigation/config/ekf_params.yaml` - EKF sensor fusion
- `usv_navigation/params/nav2_params.yaml` - Nav2 behavior
- `usv_description/urdf/usv.urdf.xacro` - Robot model
- Launch file parameters for each node

## License

MIT License

## Maintainer

Amandeep (amandeep@trideltechnologies.com)
