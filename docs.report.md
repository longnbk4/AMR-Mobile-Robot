# AMR Mini (A3) — Final Project Report

**Author:** Nguyen Bao Long ([longnbk4](https://github.com/longnbk4))  
**Submission:** MechaMind Labs AMR Mastery — Hardware Track  
**Project:** [AMR-Mobile-Robot](https://github.com/longnbk4/AMR-Mobile-Robot)  
**Environment:** Ubuntu 22.04, ROS 2 Humble, Gazebo Classic, ESP32-S3 and Raspberry Pi

## 1. What I built

AMR Mini (A3) is a two-wheel differential-drive autonomous mobile robot developed as my graduation project for indoor material transport in warehouses and workshops. The objective was to integrate mechanical modeling, embedded motor control, laser sensing, localization, autonomous navigation, and a user interface into a functional physical robot. The system supports manual driving, occupancy-grid mapping, map storage, navigation to selected destinations, and ordered waypoint routes through a browser-based dashboard.

![AMR Mini robot and hardware overview](../assets/tong_quan_robot.png)

The robot uses two driven wheels, two ball casters, a two-layer chassis, a YDLidar X3 scanner, an ESP32-S3 microcontroller, and a Raspberry Pi. The mechanical model defines a 240 × 190 mm chassis, a wheel radius of 34 mm, and a wheel separation of 131 mm. ROS 2 runs on the Raspberry Pi and a networked host PC. The ESP32 handles motor commands and encoder measurements, while the PC performs the computationally intensive navigation tasks.

## 2. System architecture

The system is organized into hardware, sensing and state estimation, navigation, and operator-interface layers. The Raspberry Pi runs the nodes directly connected to USB devices. The PC runs the remaining ROS 2 nodes, and both computers share the same local network and ROS domain.

```mermaid
flowchart TD
    subgraph PC[Host PC]
        WEB[Web dashboard and RViz]
        SLAM[SLAM Toolbox]
        NAV[AMCL and Nav2]
        RF[RF2O scan matching]
        WHEEL[Command-derived odometry]
        EKF[robot_localization EKF]
        SMOOTH[Velocity smoother]
        SAFE[Collision Monitor]
        WEB --> NAV
        RF --> EKF
        WHEEL --> EKF
        EKF -->|/odom| SLAM
        EKF -->|/odom| NAV
        NAV --> SMOOTH
        SMOOTH -->|/cmd_vel_raw| SAFE
    end
    subgraph PI[Raspberry Pi]
        LIDAR[LiDAR driver and filter]
        KIN[Differential-drive kinematics]
        SERIAL[Serial bridge]
        KIN -->|/wheel_rpm_cmd| SERIAL
    end
    subgraph HW[Robot hardware]
        SENSOR[YDLidar X3]
        ESP[ESP32-S3 firmware]
        MOTOR[Motor drivers and encoders]
        ESP <--> MOTOR
    end
    SENSOR --> LIDAR
    LIDAR -->|/scan| RF
    LIDAR -->|/scan| SLAM
    LIDAR -->|/scan| NAV
    LIDAR -->|/scan| SAFE
    SAFE -->|/cmd_vel| KIN
    WEB -->|teleoperation| KIN
    SAFE -->|/cmd_vel| WHEEL
    WEB -->|teleoperation| WHEEL
    SERIAL <-->|USB serial and RPM feedback| ESP
```

During autonomous operation, Nav2 receives a target pose, plans a path using NavFn, and produces velocity commands with the configured local controller. The available controllers are DWB, Regulated Pure Pursuit, and MPPI. Commands pass through velocity smoothing and LiDAR-based collision monitoring before reaching the differential-drive kinematics node. The node converts linear velocity and yaw rate to left and right wheel RPM setpoints and sends them to the ESP32 through a serial bridge.

SLAM Toolbox builds the environment map at a configured resolution of 0.05 m per cell. When a saved map is loaded, AMCL estimates the global robot pose. The EKF publishes local odometry at 30 Hz by combining command-derived linear and angular velocities with RF2O scan-matching pose estimates. The TF chain is `map → odom → base_footprint → base_link → laser_link`. Global corrections come from SLAM Toolbox or AMCL, while the EKF provides a continuous local transform for navigation.

## 3. What I changed from the reference robot, and why

AMR Mini uses my graduation-project chassis and a custom URDF/Xacro model containing the measured wheel geometry, caster placement, and LiDAR mounting position. The physical implementation uses the YDLidar X3 and a Raspberry Pi/ESP32-S3 architecture with a separate PC for navigation. The repository includes a Gazebo Classic differential-drive simulation model and RViz configurations.

The motor-control implementation uses a Python ROS 2 kinematics node and a USB serial bridge to the ESP32. The firmware supports signed RPM commands, encoder telemetry, and configurable PID control at 50 Hz. Its current pin configuration uses a PWM and two direction signals per motor. The firmware and robot geometry can therefore be calibrated independently of the navigation stack.

A major feature of this project is the web operator interface. It uses a ROS 2 Python backend, HTTP and WebSocket communication, and locally bundled frontend resources. The dashboard allows a user to drive the robot, start or stop mapping and navigation, save maps, set the initial pose, manage waypoints, and execute multi-stop tasks without manually launching each ROS 2 application. The route manager supports confirmation at delivery points, cancellation, repeat operation, and return to a configured home waypoint.

## 4. Three technical challenges and my solutions

### 4.1. Odometry drift and unstable heading estimates

Accurate odometry was a challenge because motor encoder calibration was not fully validated and raw IMU yaw could introduce heading noise. The previous design described in the source comments directly integrated motion and applied raw IMU heading. The revised implementation separates the data sources and uses an EKF to estimate a smoother planar state. RF2O provides position and yaw estimates from successive laser scans, while a command-derived odometry node supplies linear and angular velocity estimates. Only the EKF publishes `odom → base_footprint`, avoiding competing TF broadcasters. Three selectable odometry modes support testing each source independently and together.

### 4.2. Motor response and reliable hardware communication

Small PWM commands may be insufficient to start the motors under load. The implementation addresses this by compensating for the motor dead zone, limiting wheel RPM commands, and scaling both wheel commands together to preserve the intended turning radius. The ESP32 exposes a browser-based PID tuning tool and reports the measured wheel RPM. The Pi kinematics node and firmware both implement a 500 ms command timeout to stop the motors if new commands are lost. Closed-loop PID is disabled in the default physical bringup while encoder pulse counts and gains require further calibration.

### 4.3. Navigation near obstacles and in narrow indoor spaces

The physical robot requires an appropriate footprint, velocity limits, and obstacle inflation settings. For example, the DWB configuration limits the maximum forward velocity to 0.4 m/s and uses an inflation radius of 0.22 m. A dedicated collision monitor processes laser scans after velocity smoothing using stop, slowdown, and footprint-approach regions. An audible alarm can notify the operator when an obstacle blocks navigation. The web route manager also stops a mission when a navigation goal fails or is canceled, preventing the application from blindly proceeding to the next destination.

## 5. Results and limitations

The graduation project includes photographs of the physical AMR, its control PCB, and indoor experiments with boxes and other obstacles. Seven recorded map sets preserve occupancy-grid and SLAM serialization files for later localization, navigation, and comparison. The software also includes independent tests for map management, process management, and waypoint task handling.

| Physical experiment 1 | Physical experiment 2 |
| --- | --- |
| [Robot in a marked test area and map visualization](../assets/ket_qua_1.png) | [Robot in an indoor environment and navigation visualization](../assets/ket_qua_2.png) |

Two short time-lapse recordings provide additional physical-robot evidence.

- [Hardware demonstration 1](https://drive.google.com/file/d/13AW79PNY3TwAEPkaBxY4uwB9QTv1CAD9/view)
- [Hardware demonstration 2](https://drive.google.com/file/d/12fw_IxAX9yQEfZX1WO9iWqLpULlFs5SE/view)

The project implements the main mapping, localization, navigation, and waypoint-management functions. However, the available recordings are short and do not establish an independently measured continuous capstone mission. The following limitations remain.

- The default wheel odometry is derived from commanded velocity. Encoder-based odometry requires additional calibration and integration before it can be treated as a reliable measurement.
- The firmware supports PID control, but measured encoder pulses per revolution and final PID gains still require validation on the physical robot.
- The application can return to a configured home or dock waypoint. Camera-guided docking alignment, physical charging, and undocking have not been established by the submitted source and recordings.
- Quantitative localization error, waypoint success rate, and battery endurance were not recorded in the available project artifacts. A complete continuous Gazebo mission is also not documented in those artifacts.

## 6. Future improvements

The next development priority is to calibrate encoder measurements and PID gains on both wheels, integrate measured wheel odometry into the EKF, and compare it with RF2O. I would then evaluate DWB, RPP, and MPPI using repeatable indoor routes and record goal accuracy, task completion rate, and obstacle-response behavior. A future docking subsystem would add a custom station, approach-pose control, reliable final alignment, and feedback confirming successful docking and charging. Finally, I would document an end-to-end simulation and physical-robot mission with reproducible test results.

## References and implementation files

- [AMR Mastery reference project and certification](https://github.com/MechaMind-Labs/AMR-Mastery)
- [Robot model and Gazebo configuration](../src/a3_description/)
- [Hardware bringup and state-estimation configuration](../src/a3_bringup/)
- [Kinematics and serial communication](../src/a3_driver/)
- [ESP32 firmware and PID tuning tool](../firmware/diff_tune_PID/)
- [SLAM Toolbox, AMCL, and Nav2 configuration](../src/atlas_slam/)
- [Web dashboard and route manager](../src/a3_web/)
- [Recorded map sets](../src/a3_maps/)
