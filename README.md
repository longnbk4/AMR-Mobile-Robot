# AMR Mini — Autonomous Mobile Robot

![ROS 2 Humble](https://img.shields.io/badge/ROS_2-Humble-22314E?logo=ros)
![Navigation](https://img.shields.io/badge/Navigation-Nav2-blue)
![SLAM](https://img.shields.io/badge/SLAM-slam__toolbox-green)
![Platform](https://img.shields.io/badge/Platform-ESP32_%7C_Raspberry_Pi-red)

AMR Mini (A3) is a differential-drive autonomous mobile robot developed as a graduation project for indoor material transport in warehouses and workshops. It combines a physical robot, a ROS 2 navigation stack, an embedded motor-control interface, and a browser-based operator interface.

![AMR Mini robot overview](assets/tong_quan_robot.png)

## Key features

- 2D occupancy-grid mapping with SLAM Toolbox and a YDLidar X3.
- Map-based localization with AMCL and autonomous path planning with Nav2.
- Differential-drive kinematics, ESP32 serial communication, and wheel-speed telemetry.
- RF2O laser odometry and Extended Kalman Filter (EKF) state estimation.
- Configurable DWB, Regulated Pure Pursuit (RPP), and MPPI navigation controllers.
- LiDAR-based collision monitoring and an audible obstacle warning.
- A responsive web interface for teleoperation, map management, waypoint navigation, and multi-stop delivery routes.
- URDF/Xacro robot modeling, RViz visualization, Gazebo Classic simulation support, and an independent web-interface demo.

## System architecture

The physical robot uses a distributed architecture. The Raspberry Pi runs the hardware-facing nodes, while a host PC handles state estimation, mapping, navigation, and the web interface. Both computers communicate over the local network using ROS 2.

```mermaid
flowchart TD
    subgraph PC[Host PC]
        WEB[Web interface / RViz]
        SLAM[SLAM Toolbox]
        NAV[AMCL and Nav2]
        RF2O[RF2O laser odometry]
        WHEEL[Command-based odometry]
        EKF[robot_localization EKF]
        SAFE[Collision Monitor]
        WEB --> NAV
        NAV --> SAFE
        RF2O --> EKF
        WHEEL --> EKF
        EKF --> SLAM
        EKF --> NAV
    end
    subgraph PI[Raspberry Pi]
        LIDAR[YDLidar X3 driver and filter]
        KIN[Differential-drive kinematics]
        SERIAL[USB serial bridge]
        KIN --> SERIAL
    end
    subgraph ROBOT[Physical robot]
        ESP[ESP32-S3 firmware]
        MOTORS[BTS7960 drivers, DC motors and encoders]
        SENSOR[YDLidar X3]
        ESP <--> MOTORS
    end
    SENSOR --> LIDAR
    LIDAR -->|/scan| SLAM
    LIDAR -->|/scan| RF2O
    LIDAR -->|/scan| NAV
    LIDAR -->|/scan| SAFE
    SAFE -->|/cmd_vel| KIN
    SAFE -->|/cmd_vel| WHEEL
    SERIAL <-->|USB serial| ESP
```

The TF chain follows `map → odom → base_footprint → base_link → laser_link`. SLAM Toolbox or AMCL provides the map-to-odometry transform, and the EKF publishes the odometry-to-robot transform.

## Hardware

| Component | Role |
| --- | --- |
| Raspberry Pi | ROS 2 hardware bringup and USB device communication |
| Host PC | SLAM, localization, navigation, RViz, and web application |
| ESP32-S3 | Motor commands, encoder reading, and wheel-speed control |
| BTS7960 motor drivers | Differential-drive motor actuation |
| Encoder-equipped DC motors | Locomotion and wheel-speed measurement |
| YDLidar X3 | 2D laser scanning for mapping, odometry, and obstacle detection |
| Custom control PCB | Integration of the robot's electrical control system |

![Control PCB design](assets/pcb_dieu_khien.png)

## Repository structure

```text
AMR-Mobile-Robot/
├── README.md
├── assets/                   # Robot, PCB, and experimental results
├── firmware/
│   └── diff_tune_PID/        # ESP32 firmware and browser-based PID tuner
└── src/                     # ROS 2 workspace packages and map data
    ├── a3_bringup/           # Raspberry Pi / PC bringup and EKF configuration
    ├── a3_description/       # URDF, Xacro, RViz, and Gazebo launch files
    ├── a3_driver/            # Kinematics, serial bridge, and odometry
    ├── a3_maps/              # Recorded maps and SLAM pose graphs
    ├── a3_sdk/               # YDLidar and RF2O third-party packages
    ├── a3_web/               # ROS 2 web server and operator interface
    └── atlas_slam/           # SLAM, AMCL, Nav2, and collision monitoring
```

The repository root is also the ROS 2 workspace root. Recorded maps are stored in `src/a3_maps/` with YAML, PGM, data, and pose-graph files. The application-ready default map is in `src/a3_maps/map1/`.

## Installation

### Prerequisites

- Ubuntu 22.04 with ROS 2 Humble.
- Git, CMake, a C++ build toolchain, `rosdep`, and `colcon`.
- PlatformIO for building and uploading the ESP32 firmware.
- Raspberry Pi and host PC connected to the same LAN with matching `ROS_DOMAIN_ID` settings for physical-robot operation.

Install the [YDLidar-SDK](https://github.com/YDLIDAR/YDLidar-SDK) using its upstream build instructions before building the workspace. The ROS 2 driver included here depends on that SDK. See the [bundled driver documentation](src/a3_sdk/ydlidar_ros2_driver/README.md) for details.

### Build the ROS 2 workspace

```bash
git clone https://github.com/longnbk4/AMR-Mobile-Robot.git
cd AMR-Mobile-Robot

source /opt/ros/humble/setup.bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

If rosdep has never been initialized on the machine, run `sudo rosdep init` before `rosdep update`. Source ROS 2 and the workspace overlay in every new terminal used below.

### Build and upload the ESP32 firmware

From the repository root, with PlatformIO available on your machine:

```bash
cd firmware/diff_tune_PID
pio run
pio run -t upload --upload-port /dev/ttyACM0
```

Adjust the serial port to match your ESP32. The firmware targets `esp32-s3-devkitc-1` and uses the Arduino framework. Its browser-based tuning tool is available at [`tools/web/pid_tuner.html`](firmware/diff_tune_PID/tools/web/pid_tuner.html). See the [PID tuning guide](firmware/diff_tune_PID/Quy_trinh_tune_PID.md) for the wiring and calibration procedure.

## Running the physical robot

### 1. Bring up the hardware

On the Raspberry Pi:

```bash
ros2 launch a3_bringup bringup_pi.launch.py \
  esp32_port:=/dev/ttyACM0 lidar_port:=/dev/ttyUSB0
```

On the host PC:

```bash
ros2 launch a3_bringup bringup_pc.launch.py odom_source:=both
```

Check that `/scan`, `/odom`, and `/tf` are available. The `odom_source` argument also supports `wheel_only` and `rf2o_only` for troubleshooting.

### 2. Manual control and mapping

In separate host-PC terminals:

```bash
ros2 launch atlas_slam slam.launch.py
```

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Drive around the environment while monitoring the occupancy grid in RViz. Once the map is complete, save it from another terminal in the workspace root:

```bash
mkdir -p src/a3_maps/new_map
ros2 run nav2_map_server map_saver_cli -f src/a3_maps/new_map/new_map
```

### 3. Localization and autonomous navigation

Stop the mapping and teleoperation sessions while keeping the hardware bringup running. Launch Nav2 with a recorded map:

```bash
ros2 launch atlas_slam navigation.launch.py \
  map:="$(pwd)/src/a3_maps/map1/map1.yaml" controller:=dwb
```

Select **2D Pose Estimate** in RViz to initialize AMCL, then use **Nav2 Goal** to send a navigation target. The `controller` argument supports `dwb`, `rpp`, and `mppi`.

### 4. Browser-based control

As an alternative to manually launching the PC navigation stacks, keep the Raspberry Pi hardware bringup running and launch the web application on the host PC:

```bash
ros2 launch a3_web web.launch.py maps_dir:="$(pwd)/src/a3_maps"
```

Open `http://<host-pc-ip>:8080` from a browser connected to the same LAN. The interface supports manual driving, mapping, saving maps, setting the initial pose, recording waypoints, and running ordered waypoint routes. It is designed for a trusted local network and has no login by default.

| SLAM mapping | Autonomous navigation |
| --- | --- |
| ![Mapping interface](src/a3_web/docs/quet_ban_do.png) | ![Navigation interface](src/a3_web/docs/dieu_huong.png) |

![Mobile dashboard](src/a3_web/docs/mobile.png)

For further configuration and usage examples, see the [web application documentation](src/a3_web/README.md).

## Simulation and interface testing

The Gazebo Classic launch file spawns the A3 robot model. A custom Gazebo world can be supplied through the `world` argument.

```bash
ros2 launch a3_description gazebo.launch.py rviz:=true
```

For a custom world, provide its `.world` file using `world:=/absolute/path/to/your.world`. SLAM and navigation launch files accept `use_sim_time:=true` when running against simulated sensors and odometry.

For web-interface development without physical hardware:

```bash
ros2 launch a3_web demo.launch.py
```

The web demo uses simulated robot data and mock navigation services to exercise the dashboard. Full Gazebo SLAM and Nav2 mission validation requires a separate simulation run.

## Experimental results

The following photographs and screenshots are included with the graduation project as evidence of the implemented robot and its operation.

| Experimental result 1 | Experimental result 2 |
| --- | --- |
| ![Experimental result 1](assets/ket_qua_1.png) | ![Experimental result 2](assets/ket_qua_2.png) |

Seven recorded experimental map sets are available in [`src/a3_maps/`](src/a3_maps/). The repository also provides several Nav2 controller configurations and selectable odometry sources to support comparison and troubleshooting.

## Hardware demonstration videos

The following short, time-lapse recordings show the physical AMR Mini during graduation-project experiments. Both videos are hosted on Google Drive.

| Recording | Link |
| --- | --- |
| Hardware demonstration 1 | [Watch video](https://drive.google.com/file/d/13AW79PNY3TwAEPkaBxY4uwB9QTv1CAD9/view) |
| Hardware demonstration 2 | [Watch video](https://drive.google.com/file/d/12fw_IxAX9yQEfZX1WO9iWqLpULlFs5SE/view) |

These recordings provide supplementary evidence of the physical robot. The full-length continuous capstone recording required by the AMR Mastery Hardware Track is still pending.

## Engineering decisions and current limitations

- The split Raspberry Pi/PC deployment keeps USB motor and LiDAR communication on the robot and moves computationally intensive navigation tasks to the host PC.
- RF2O scan matching supplies pose information to the EKF, alongside velocity estimates derived from commanded motion. Encoder RPM feedback is available through the serial interface; the default odometry node currently integrates velocity commands.
- The ESP32 supports PID speed control and a tuning interface. The default physical bringup uses open-loop RPM-to-PWM mapping until reliable gains are configured.
- The current navigation stack supports waypoint routes and returning to a configured destination. Docking alignment and physical charging are future validation tasks for the AMR Mastery capstone.
- Quantitative navigation accuracy, repeatability, and battery endurance measurements will be added to the project report as evidence becomes available.

## AMR Mastery certification submission

**Track: Hardware Track.** This repository contains my graduation project, AMR Mini (A3), and is being prepared for the MechaMind Labs AMR Mastery Certificate of Completion. I have completed the course lessons and tracked my study progress in a spreadsheet. Assignment-specific evidence is still being organized.

### Demonstrations and evidence

| Item | Status |
| --- | --- |
| ROS 2 workspace and hardware firmware | [ROS 2 packages](src/) and [ESP32 firmware](firmware/diff_tune_PID/) |
| Physical robot photographs and experimental results | [Project assets](assets/) |
| Hardware demonstration | [Two short physical robot recordings](#hardware-demonstration-videos); full-length mission evidence pending |
| Gazebo capstone mission | Complete mission video pending |
| Course progress (AS01–AS22) | Course study completed; individual assignment evidence pending |
| Final technical report | Pending |
| Submission version | `v1.0-submission` (planned review tag) |

### Available project material

| Assignment | Relevant material | Evidence status |
| --- | --- | --- |
| AS08 — URDF and RViz | [Robot description](src/a3_description/) | Model and launch files available |
| AS09 — Obstacle avoidance | [Collision monitoring configuration](src/atlas_slam/config/collision_monitor_params.yaml) | Implementation available; Gazebo demonstration pending |
| AS14 — SLAM mapping | [SLAM launch](src/atlas_slam/launch/slam.launch.py) | Implementation available |
| AS15 — Map saving | [Recorded maps](src/a3_maps/) | Map artifacts available |
| AS16 — Nav2 navigation | [Navigation launch](src/atlas_slam/launch/navigation.launch.py) | Implementation available |
| AS17 — Patrol and docking | [Waypoint task management](src/a3_web/a3_web/tasks.py) | Route support available; docking mission evidence pending |
| AS18 — Hardware bringup | [Bringup package](src/a3_bringup/) and [firmware](firmware/diff_tune_PID/) | Hardware code and images available |
| AS19 — Hardware mapping | [Recorded maps](src/a3_maps/) and [mapping screenshot](src/a3_web/docs/quet_ban_do.png) | Project artifacts available |
| AS20 — Hardware navigation | [Navigation screenshot](src/a3_web/docs/dieu_huong.png) and [Nav2 configuration](src/atlas_slam/config/) | Project artifacts available |
| AS21 — Hardware patrol, docking and undocking | [Waypoint task management](src/a3_web/a3_web/tasks.py) | Route support available; docking and undocking evidence pending |
| AS22 — GitHub publication | [Public repository](https://github.com/longnbk4/AMR-Mobile-Robot) | Published with English documentation |

The project artifacts above are relevant to the assignments. Completion of each assignment will be documented separately with its own implementation and evidence. The full continuous capstone mission recording and the required YouTube submission link remain pending.

See the [official AMR Mastery certification requirements](https://github.com/MechaMind-Labs/AMR-Mastery/blob/main/CERTIFICATION.md).

## Technical Report

[Read the full project report](docs/report.md)


## Author and acknowledgments

Graduation project by [@longnbk4](https://github.com/longnbk4).

Related resources and third-party components:

- [MechaMind Labs — AMR Mastery and MechaBot](https://github.com/MechaMind-Labs/AMR-Mastery), the certification program and reference project.
- [ROS 2](https://docs.ros.org/en/humble/) and [Nav2](https://docs.nav2.org/).
- [SLAM Toolbox](https://github.com/SteveMacenski/slam_toolbox).
- [YDLidar SDK](https://github.com/YDLIDAR/YDLidar-SDK) and [YDLidar ROS 2 driver](https://github.com/YDLIDAR/ydlidar_ros2_driver).
- [RF2O Laser Odometry](https://github.com/MAPIRlab/rf2o_laser_odometry).
- [Frontend vendor dependencies and licenses](src/a3_web/static/vendor/README.md).

The original project describes its own code as Apache-2.0. Bundled third-party libraries retain their original licenses and notices.
