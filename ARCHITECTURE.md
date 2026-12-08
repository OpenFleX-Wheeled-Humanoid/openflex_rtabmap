# OpenFlex RTAB-Map System Architecture and Algorithms

English | [简体中文](ARCHITECTURE_ZH.md)

> This document is intended for developers and integration engineers. It details the overall architecture, inter-package relationships, data flows, TF trees, core algorithms, and defense-in-depth safety pipeline of `openflex_rtabmap`. For quick-start usage instructions, see [README.md](README.md); for a file-by-file configuration index, see [config/README.md](config/README.md).

---

## 1. System Architecture Overview

`openflex_rtabmap` is a unified mapping, relocalization, and autonomous navigation package tailored for the OpenFlex four-wheel independent steering and driving (swerve) chassis. Built on top of official **RTAB-Map** (SLAM, loop closure, and relocalization) and **Nav2** (planning, control, and safety supervision), it adds custom perception preprocessing, tri-source odometry fusion, SE(2) global planning, omnidirectional MPPI control, custom costmap layers, behavior-tree guards, and multi-stage motion safety interlocks designed specifically for holonomic swerve kinematics and Livox MID-360 non-repetitive scan patterns.

### 1.1 Layered Architecture

```mermaid
flowchart TB
    subgraph UI["User Interface & Configuration Layer"]
        GUI["openflex_gui\nControl Center Navigation Page"]
        RVIZ["RViz2 + Custom Panels\nNavigationControls / SpeedLimits / SwerveBase"]
        CFG["~/.openflex/*.yaml\nCamera & LiDAR Deployment Config"]
    end

    subgraph NAV["Task Orchestration, Planning & Control Layer (Nav2 + Custom Plugins)"]
        BT["bt_navigator\nCustom BT Guard Nodes"]
        PLAN["planner_server\nSe2Planner (SE(2) Lattice + Shared Motion Cost)"]
        CTRL["controller_server\nRotationShim + OpenFlex MPPI + 6 Critics"]
        CM["global_costmap / local_costmap\nRollingStatic + TransientObstacle + InscribedInflation"]
    end

    subgraph SAFE["Command Arbitration & Multi-Stage Safety Layer"]
        HF["navigation_heading_filter\nLow-Speed Heading Low-Pass Filter"]
        VS["velocity_smoother\nIndependent Nav / Manual Smoothers"]
        SL["navigation_speed_limiter\nLive Speed & Sector Limits"]
        ARB["command_arbiter\nManual Priority + Localization Interlock"]
        COL["collision_monitor\nPoint-Cloud Slowdown / Approach Guard"]
        GRD["navigation_costmap_guard\nFull Braking Swept-Footprint Check + Overlap Escape"]
    end

    subgraph SLAM["Localization & Mapping Engine Layer (RTAB-Map + EKF)"]
        RTAB["rtabmap_slam / rtabmap\nMapping & Read-Only Relocalization"]
        SMO["map_odom_smoother\nMedian Filter + Odom Gate + Damped Smoothing"]
        MON["localization_monitor / nav_lifecycle_gate\nLocalization Health State Machine"]
        EKF["wheel_imu_ekf + navigation_sensor_covariance\nWheel + Debiased IMU + Anchored ICP Fusion"]
        ICP["rtabmap_odom / icp_odometry\nLiDAR Scan-to-Map Odometry"]
    end

    subgraph PERC["Point-Cloud Perception & Filtering Layer"]
        PRE["livox_preprocessor (C++)\nSingle Sub, Dual Out: Deskew / Self-Filter / Quality"]
        VAL["mapping_cloud_validator (C++)\nMapping Cross-Frame Voxel Confirmation"]
        CONF["global_obstacle_confirmation (Py)\nCanonical Height Band + Ghost/Support Filter + Confirmation"]
    end

    subgraph HW["Hardware Drivers & Low-Level Control Layer"]
        LIVOX["livox_ros_driver2\nMID-360 Point Cloud & IMU"]
        CAM["realsense2_camera\nD435 RGB-D (Camera Mode)"]
        SWERVE["swerve_bringup / swerve_controller\nros2_control Swerve Actuation & Wheel Odom"]
        URDF["swerve_description\nURDF & Single Source of Chassis Geometry"]
    end

    GUI -->|"ros2 launch / policy.py"| SLAM
    GUI -->|"map_annotations / map_holes"| NAV
    CFG --> HW
    RVIZ <--> NAV
    RVIZ -->|"Manual /cmd_vel"| VS

    LIVOX --> PRE
    LIVOX -->|"IMU -> imu_time_relay -> Madgwick"| EKF
    CAM --> RTAB
    SWERVE -->|"/odom"| EKF
    URDF --> HW

    PRE -->|"/rtabmap/scan_cloud(_filtered)"| VAL
    VAL -->|"/rtabmap/scan_cloud"| RTAB
    PRE --> ICP
    PRE -->|"/rtabmap/livox_safety"| CONF
    ICP --> EKF
    EKF -->|"/odom_fused"| RTAB
    EKF -->|"/odom_fused"| NAV
    RTAB -->|"/rtabmap/info"| SMO
    SMO -->|"map -> odom"| MON
    MON --> ARB
    MON --> BT

    CONF -->|"/rtabmap/navigation_obstacle_cloud"| CM
    CONF --> COL
    CONF --> GRD
    CM --> PLAN
    CM --> CTRL
    BT <--> PLAN
    BT <--> CTRL

    CTRL -->|"/rtabmap/cmd_vel_nav_mppi"| HF
    HF --> VS
    VS --> SL
    SL --> ARB
    ARB --> COL
    COL --> GRD
    GRD -->|"/rtabmap/cmd_vel_final"| SWERVE
```

---

## 2. Inter-Package Relationships

`openflex_rtabmap` consolidates the previously separate navigation components into a single hybrid ROS 2 package (`ament_cmake` + `ament_cmake_python`), while reusing existing hardware, chassis, and GUI packages in the workspace by package name without duplicating their source code.

### 2.1 Workspace Dependency Topology

```mermaid
flowchart LR
    GUI["openflex_gui\n(openflex_integrated)"]
    RTAB["openflex_rtabmap\n(openflex_chassis)"]

    DESC["swerve_description"]
    BRING["swerve_bringup"]
    SCTRL["swerve_controller"]
    PANEL["swerve_base_panel"]
    LIVOX["livox_ros_driver2"]
    P2L["pointcloud_to_laserscan"]

    EXT_RTAB["rtabmap_slam / odom / util / viz"]
    EXT_NAV2["nav2_* Stack"]
    EXT_EKF["robot_localization / imu_filter_madgwick"]
    EXT_CAM["realsense2_camera"]

    GUI -->|"Launches & imports policy, map_annotations, map_holes"| RTAB
    RTAB -->|"Reads chassis_version_6.0.yaml & URDF"| DESC
    RTAB -->|"Reuses & overrides controllers_navigation.yaml"| BRING
    RTAB -->|"C++ links swerve actuation headers (SwerveFeasibilityCritic)"| SCTRL
    RTAB -->|"Embeds Swerve Base Control in mapping RViz"| PANEL
    RTAB -->|"Subscribes to CustomMsg & writes runtime JSON"| LIVOX
    RTAB -->|"3D cloud to 2D LaserScan (optional AMCL)"| P2L
    RTAB --> EXT_RTAB
    RTAB --> EXT_NAV2
    RTAB --> EXT_EKF
    RTAB --> EXT_CAM
```

### 2.2 Responsibilities Across Workspace Packages

| Package | Direction | Integration Mechanism & Responsibility Boundary |
| --- | --- | --- |
| `openflex_gui` | Upstream caller | The Control Center **Navigation** page directly imports `openflex_rtabmap.policy`, `map_annotations`, and `map_holes` to manage map folders, mode selection dialogs, no-go brush/eraser editing, and post-mapping auto-export, while launching `mapping.launch.py`, `navigation.launch.py`, and `tools.launch.py` as subprocesses. |
| `swerve_description` | Dependency | **Single source of truth** for chassis geometry: `hardware.launch.py`, `stack.py`, and `tools/fit_robot_footprint.py` read `config/chassis_version_6.0.yaml` (`wheel_radius=0.075`, `wheelbase=0.42`, `track_width=0.547`) and `urdf/swerve.urdf.xacro` (`base_link` sits exactly `0.17 m` above the floor). |
| `swerve_bringup` | Dependency | `hardware.launch.py` reuses `config/controllers_navigation.yaml`, rewriting `cmd_vel_topic` to `/rtabmap/cmd_vel_final` and disabling `enable_odom_tf` (so this package's odometry/EKF owns `odom -> base_link`). `stack.py` also reads module deadband, wheel speed/accel limits, and steering alignment thresholds from the same file and passes them to MPPI's `SwerveFeasibilityCritic` and `navigation_costmap_guard`, keeping planning, control, guards, and hardware on one physical contract. |
| `swerve_controller` | Build/runtime dependency | Executes four-wheel steering and drive via `ros2_control` at runtime; at build time `openflex_mppi_critics` links against its actuation headers so MPPI scores trajectories with the exact hardware module kinematics. |
| `swerve_base_panel` | Runtime dependency | Embedded inside `rviz/mapping.rviz` as the **Swerve Base Control** panel for driving the chassis via `/cmd_vel` during mapping. |
| `livox_ros_driver2` | Build/runtime dependency | `hardware.launch.py` reads `~/.openflex/lidar_config.yaml`, generates the runtime driver JSON, and launches `livox_ros_driver2_node` (`xfer_format=1`, `CustomMsg`); `livox_preprocessor` subscribes directly to the raw per-point timestamped and tagged `CustomMsg`. |
| `pointcloud_to_laserscan` | Runtime dependency | Projects `/rtabmap/scan_cloud` into 2D `/rtabmap/scan` (`[-0.10, 1.50] m`) for optional AMCL fallback and `global_scan_localizer`. |

### 2.3 Internal Targets (C++ Libraries / Nodes & Python Nodes)

Although packaged as one ROS 2 package, `CMakeLists.txt` exports separate shared libraries per plugin family so `pluginlib` and `BehaviorTree.CPP` can load them by library name:

| Category | Target Name(s) | Source / Plugin Descriptor | Core Responsibility |
| --- | --- | --- | --- |
| **Shared Geometry Library** | `openflex_nav_geometry` | `src/openflex_nav_core/rectangle_collision.cpp` | Exact concave polygon collision and penetration depth checks; also exposed to Python via `ctypes` (`openflex_rtabmap/nav_core/geometry.py`). |
| **C++ Perception Nodes** | `livox_preprocessor`, `mapping_cloud_validator`, `pointcloud2_livox_filter` | `src/openflex_livox_preprocessor/` | Native Livox deskewing and dual-output filtering, cross-frame voxel confirmation for mapping, and PointCloud2 filtering utility. |
| **Global Planner Plugin** | `openflex_se2_search`, `openflex_se2_planner_plugin` | `plugins/nav2_core_plugins.xml` | `openflex_se2_planner/Se2Planner`: SE(2) lattice search and any-angle shortcutting. |
| **Controller Plugins** | `openflex_mppi_controller`, `openflex_rotation_shim_controller` | `plugins/nav2_core_plugins.xml` | Custom MPPI controller (independent runtime speed ceilings, acceleration prediction, noise scaling) and Rotation Shim controller. |
| **MPPI Critics** | `openflex_mppi_execution_context`, `openflex_mppi_critics` | `plugins/mppi_critics_plugins.xml` | Six custom critics plus thread-local execution context (see Section 4.5). |
| **Costmap Plugins** | `openflex_costmap_layers`, `transient_obstacle_layer`, `openflex_mppi_inflation_layer` | `plugins/nav2_costmap_2d_plugins.xml` | `RollingStaticLayer`, `TransientObstacleLayer`, and `InscribedRadiusInflationLayer`. |
| **Behavior Tree Plugins** | `openflex_nav_bt_nodes` | `src/openflex_nav_bt_plugins/path_nodes.cpp` | 17 custom BT condition/action/decorator nodes for manual override pause, localization-loss pause, hold-and-replan, anti-chatter route switching, and recovery orchestration. |
| **RViz Panels** | `openflex_navigation_rviz_panel` | `plugins/rviz_plugins.xml` | `NavigationControlsPanel` (Single Goal / Waypoints / Through Poses & task controls) and `SpeedLimitsPanel` (live linear/angular speed ceilings). |
| **Python Orchestration Nodes** | 14 nodes | `openflex_rtabmap/*.py` | `imu_time_relay`, `odom_relay`, `navigation_sensor_covariance`, `map_odom_smoother`, `localization_monitor`, `nav_lifecycle_gate`, `global_scan_localizer`, `global_obstacle_confirmation`, `footprint_publisher`, `navigation_heading_filter`, `navigation_speed_manager`, `navigation_speed_limiter`, `command_arbiter`, `navigation_costmap_guard`. |

---

## 3. Coordinate Frames (TF Tree) and Core Topic Contracts

### 3.1 Mapping vs. Navigation TF Trees

Transform ownership is strictly partitioned in both modes so no two nodes ever race to broadcast the same TF edge:

```text
[Mapping Mode: mapping.launch.py]
map ──(rtabmap)──▶ odom ──(icp_odometry)──▶ base_link_stabilized ──(imu_to_tf)──▶ base_link ──(robot_state_publisher)──▶ mid360_link / d435_link / 4×wheels

[Navigation Mode: navigation.launch.py (Default RTAB-Map Localization)]
map ──(map_odom_smoother)──▶ odom ──(wheel_imu_ekf)──▶ base_link ──(robot_state_publisher)──▶ mid360_link / d435_link / 4×wheels
  Note: During navigation, rtabmap sets publish_tf=False and emits raw estimates via /rtabmap/info;
        map_odom_smoother is the sole publisher of map->odom.
        icp_odometry sets publish_tf=False and feeds wheel_imu_ekf, which is the sole publisher of odom->base_link.
        When optional AMCL fallback is enabled (use_amcl_localization:=true), amcl owns map->odom and map_odom_smoother is disabled.
```

### 3.2 Geometry, Height Reference, and Startup Safety Contract

- `base_link` sits at the chassis center, exactly **`0.17 m`** above the floor per the URDF (`chassis_height/2 + steering_link_height/2 + wheel_radius = 0.07 + 0.025 + 0.075`), meaning the floor plane lies at `z ≈ -0.17 m`.
- The Livox MID-360 sensor origin in `base_link` is approximately `(0.30, 0.0, 0.12)` m.
- Three concentric concave polygons—`body` (true chassis outline swept over full wheel steering), `collision` (`body` grown by `3 cm`), and `slowdown` (`collision` grown by an additional `4 cm`)—are generated from the URDF meshes by `tools/fit_robot_footprint.py` and stored in `config/robot/robot_footprint.yaml`. At navigation startup, `stack.py:navigation_safety_contract()` enforces strict parity across `local_costmap`, `global_costmap`, `robot_footprint.yaml`, velocity/acceleration limits, and height-filtered obstacle topics, aborting launch on any mismatch.

### 3.3 Core Topic Flow Summary

| Stage | Topic | Publisher(s) | Main Subscriber(s) | Purpose |
| --- | --- | --- | --- | --- |
| Raw Sensors | `/livox/lidar` (`CustomMsg`) | `livox_ros_driver2` | `livox_preprocessor` | Per-point timestamped & tagged 3D scan (8 Hz mapping, 10 Hz navigation) |
| Raw Sensors | `/livox/imu` → `/rtabmap/imu_raw_aligned` → `/rtabmap/imu_filtered` | Driver → `imu_time_relay` → `imu_filter_madgwick` | `imu_to_tf`, `navigation_sensor_covariance` | Clock-aligned IMU filtered via Madgwick (ENU, no mag) |
| Cloud Preprocessing | `/rtabmap/scan_cloud_filtered` → `/rtabmap/scan_cloud` | `livox_preprocessor` → `mapping_cloud_validator` | `icp_odometry`, `rtabmap`, `pointcloud_to_laserscan` | Temporally validated during mapping; direct output during navigation |
| Live Obstacles | `/rtabmap/livox_safety` → `/rtabmap/navigation_obstacle_cloud` | `livox_preprocessor` → `global_obstacle_confirmation` | `local/global_costmap`, `collision_monitor`, `navigation_costmap_guard` | Canonical height-filtered, confirmed dynamic obstacle cloud |
| Ray Clearing | `/rtabmap/livox_no_return_clearing` | `livox_preprocessor` | `transient_obstacle_layer` | Zero-return ray directions published during navigation to clear disappeared remembered obstacles |
| Odometry | `/odom` + `/rtabmap/odom_icp` → `/odom_fused` | Base + `icp_odometry` → `navigation_sensor_covariance` → `wheel_imu_ekf` | `rtabmap`, `bt_navigator`, `controller_server`, `navigation_costmap_guard` | Low-latency tri-source fused local odometry (Reliable QoS) |
| Global Pose | `/rtabmap/info` → `/rtabmap/localization_state` | `rtabmap` → `map_odom_smoother` / `localization_monitor` | `command_arbiter`, `bt_navigator`, `nav_lifecycle_gate`, `transient_obstacle_layer` | Global match info, correction handshake, and localization health status |
| Velocity Chain | `/rtabmap/cmd_vel_nav_mppi` → `..._heading_filtered` → `..._smoothed` → `..._speed_limited` → `..._selected` → `..._collision_checked` → `/rtabmap/cmd_vel_final` | `controller_server` → Filter → Smoother → Limiter → Arbiter → Collision Monitor → Costmap Guard | `swerve_drive_controller` | Multi-stage command conditioning and safety pipeline |

---

## 4. Core Algorithms and Subsystem Logic

### 4.1 Perception and Point-Cloud Preprocessing Pipeline

#### 1. `livox_preprocessor` (Single-Process Dual-Branch C++ Node)
One C++ node subscribes to `/livox/lidar` (`CustomMsg`) once and generates both the mapping/localization cloud and the navigation safety cloud from the same timestamped snapshot:
1. **Per-Point Motion Deskewing**: Interpolates TF for each point's microsecond scan offset in a motion-independent fixed frame (`base_link_stabilized` for mapping; `odom` for navigation, preventing close objects from stretching into radial tails during fast turns), then projects the deskewed scan into `base_link` at scan end.
2. **Livox Tag Filtering** (`livox_tag_filter.hpp`): Rejects low-confidence, atmospheric/multipath noise, and reserved-tag returns.
3. **Open-Ended Wedge Self-Filter** (`self_cloud_filter.yaml`): Removes returns inside an infinite `-X` opening wedge in `base_link` covering the chassis, mast, and rear self-reflections.
4. **Mapping / Localization Output** (`/rtabmap/scan_cloud(_filtered)`): Applies range (`<= 30 m`) and coarse height (`[-1.0, 3.0] m`) bounds, `15 cm` voxel neighbor support (`min_neighbor_voxels=1`, removing isolated distant returns while preserving far walls for ICP), and adaptive radius filtering (`radius_cloud_filter.yaml`, scoped to `<= 6 m`).
5. **Safety Output** (`/rtabmap/livox_safety` + `/rtabmap/livox_no_return_clearing`): Reuses the exact same chassis wedge and minimum range (`0.05 m`) without discarding isolated returns; during navigation, also publishes zero-return rays for active memory clearing in the costmaps.

#### 2. Mapping Temporal Confirmation (`mapping_cloud_validator`)
Active only during mapping between `/rtabmap/scan_cloud_filtered` and `/rtabmap/scan_cloud`: transforms returns within `6 m` of the LiDAR into `odom`, tracks a `5`-frame sliding window (`history_size=5`) of `0.20 m` voxels, and forwards points only when confirmed in at least `2` frames (`min_hits=2`). Meanwhile, `icp_odometry` consumes the unvalidated `/rtabmap/scan_cloud_filtered` directly so odometry incurs no extra latency.

#### 3. Unified Navigation Obstacle Confirmation (`global_obstacle_confirmation`)
Serves as the **single obstacle front-end** for both costmaps, Collision Monitor, and `navigation_costmap_guard`:
1. **Single `base_link` Height-Band Filter**: Transforms points to `base_link` using acquisition-time TF and keeps only `min_height: -0.10 m` (~7 cm above floor) through `max_height: 1.50 m` (~1.67 m above floor). Downstream consumers trust this cloud directly.
2. **Near-Field Dark-Surface Ghost Filter** (`same_beam_ghost_mask`): Dark objects within `0.5 m` of the MID-360 induce false foreground scatter between the sensor and the object. Returns closer than `0.5 m` are dropped when at least `2` returns within a range-graded cone (`20° / 2 cm` gap up to `0.15 m`, interpolating to `8° / 5 cm` at `0.25 m`) lie behind them within `0.7 m`.
3. **Range-Graded Neighbor Support** (`graded_support_mask`): Requires neighbors within radius $\text{clip}(0.05 \cdot r,\, 0.03,\, 0.40)$ m with stepped thresholds (`4` within `0.5 m`, `3` to `4 m`, `2` to `6 m`, `1` beyond), eliminating sparse residual ghosts while retaining real obstacles at all ranges.
4. **Radial Streak Rejection & Multi-Frame Confirmation**: Drops near-field multipath streaks (`<= 2.0 m`), then confirms voxels (`0.10 m` voxel, `0.15 m` match radius) across `confirmation_frames=2` scans in `odom`, excluding returns within `0.10 m` of saved static obstacles before publishing `/rtabmap/navigation_obstacle_cloud`.

---

### 4.2 Mapping, Export, and Map Preprocessing Lifecycle

1. **Dual Sensor Modes & Mode Locking (`policy.py`)**
   - **Camera Mode** (`sensor_mode:=camera`, default): Subscribes to D435 aligned RGB-D + Livox cloud with `rtabmap_mapping.yaml` (`Reg/Strategy=2`, visual + ICP). Databases contain both visual words and LiDAR scans and support either camera or LiDAR navigation later.
   - **LiDAR Mode** (`sensor_mode:=lidar`): Camera is not started; RTAB-Map uses `rtabmap_mapping_lidar.yaml` (`Kp/MaxFeatures=-1`, `Reg/Strategy=1`, pure ICP with graph-wide spatial proximity search `RGBD/ProximityBySpace=true`, `RGBD/ProximityMaxGraphDepth=0`).
   - The mapping mode is persisted in `<map_dir>/map_info.yaml`: `check_mapping_sensor_mode()` refuses to extend an existing database with a mismatched sensor mode, and `navigation_sensor_mode()` forces LiDAR-only navigation on LiDAR-built maps.
2. **2D Occupancy Grid Construction (RTAB-Map)**
   - Builds 2D grids strictly from the LiDAR cloud (`Grid/FromDepth=false`, `Grid/Sensor=0`, `Grid/3D=false`, `Grid/CellSize=0.05`, `Grid/RangeMax=12.0`).
   - Disables normal segmentation (`Grid/NormalsSegmentation=false`) in favor of `base_link` height thresholds (`Grid/MaxGroundHeight='-0.10'`, `Grid/MaxObstacleHeight='1.5'`), preventing flat tops of low objects (such as a 15 cm stool) from being misclassified as ground.
3. **Export & Annotation Editing**
   - `tools.launch.py` and the Control Center invoke `export_commands()` via `rtabmap-export --map --opt 2` to export the 2D occupancy grid (`.yaml` + `.pgm`) plus LiDAR cloud and OctoMap (skipping depth-dependent RGB-D clouds and meshes for LiDAR maps).
   - User brush/eraser edits in the Control Center are saved via `map_annotations.py` as `navigation/<map_id>_checked.yaml` and `.pgm`.
4. **Startup Isolated-Hole Filling (`map_holes.py`)**
   - Because navigation rejects unknown cells (`allow_unknown=false`), single unobserved cells scattered on open floor in RTAB-Map's exported grid act as 5 cm obstacles. At navigation startup, `navigation_map_yaml()` fills isolated unknown blobs of `<= 9` cells that are completely surrounded by free floor in a temporary copy served to `map_server` (leaving unknown regions along walls, edges, and the saved map untouched).

---

### 4.3 Local Odometry Fusion and Global Relocalization

#### 1. Tri-Source Local Odometry Fusion (Wheel + IMU + LiDAR ICP)
In navigation and localization modes, `local_odometry_actions()` wires three nodes to produce a slip-resistant, jump-free `/odom_fused`:
- **`icp_odometry`** (enabled by `use_lidar_odometry:=true`): Uses the EKF's `odom` frame as motion guess (`guess_frame_id='odom'`), runs 3-DoF ICP (`Reg/Force3DoF=true`), publishes `/rtabmap/odom_icp` without broadcasting TF, and auto-recovers on loss (`Odom/ResetCountdown=1`).
- **`navigation_sensor_covariance`**:
  - Conditions wheel odometry and IMU with conservative covariances and subtracts gyro bias learned strictly during verified standstills (`StationaryGyroBiasEstimator`).
  - **ICP Pose Anchoring (`IcpPoseAnchor` + `PoseHistory`)**: Interpolates `/odom_fused` at each ICP scan timestamp and anchors ICP's zero-origin (or post-reset) pose into the EKF's `odom` frame. On lost scans (covariance `>= 1000`), gaps (`> 0.5 s`), or step disagreements exceeding `5 cm` or `5°`, it re-anchors and suppresses publication for `5` warm-up samples (`icp_warmup_samples=5`), publishing `/rtabmap/odom_icp_navigation` with fixed planar variance (`0.025`) so resets or outliers never jolt `/odom_fused`.
- **`wheel_imu_ekf`** (`robot_localization/ekf_node` + `ekf_navigation.yaml`): Fuses wheel velocities, debiased IMU yaw/yaw-rate, and anchored ICP planar pose `[x, y, yaw]` with `smooth_lagged_data: true` (`history_length: 1.0 s`) to handle scan latency cleanly, owning `odom -> base_link`.

#### 2. Global Relocalization, Jump-Free Smoothing, and Health Monitoring
- **Read-Only RTAB-Map Localization**: Loads all working-memory nodes (`Mem/IncrementalMemory=false`, `Mem/LocalizationReadOnly=true`, `Mem/InitWMWithAllNodes=true`) and downsamples saved scans once on load (`Mem/LaserScanVoxelSize=0.1`). Camera mode pairs visual place recognition with Livox ICP verification (`Reg/Strategy=2`, `Icp/CorrespondenceRatio=0.3`, `Icp/MaxCorrespondenceDistance=0.75`, `Icp/MaxTranslation=1.0`); LiDAR mode uses pure ICP (`Reg/Strategy=1`).
- **`map_odom_smoother` (Continuous `map -> odom` Broadcaster)**: Consumes `/rtabmap/info` with four stabilization layers:
  1. **Median Filter** (`RecentEstimateMedian`): Takes the SE(2) median of up to `5` accepted estimates within `8 s`, suppressing single-match jitter across adjacent nodes in open spaces.
  2. **Odometry Consistency Gate** (`OdometryConsistencyGate`): Bounds acceptable `map -> odom` drift by accumulated odometry travel/rotation since the last trusted match. Out-of-envelope jumps are held while EKF carries the robot; a large relocalization is accepted only when `5` held estimates agree over real motion (`>= 0.30 m` or `>= 15°`).
  3. **Large-Correction Barrier Handshake** (`CorrectionLayerHandshake`): For corrections exceeding `0.25 m` or `8°`, handshakes over `/rtabmap/localization_correction_request` with `global_costmap`'s `transient_obstacle_layer` to pause obstacle updates while the transform converges and wait for a fresh cloud before resuming, preventing smeared obstacle trails.
  4. **Damped Kinematic Blending** (`advance_damped_se2`): Converges `map -> odom` smoothly at `30 Hz` under velocity/acceleration limits (`0.35 m/s`, `25°/s`).
- **`localization_monitor` & `nav_lifecycle_gate`**: Tracks TF/odom/cloud freshness and match status to publish `/rtabmap/localization_state` (allowing up to `8.0 m` of EKF carry-over during brief registration gaps). `nav_lifecycle_gate` exposes readiness flags without tearing down Nav2 lifecycle servers so RViz goals remain replaceable at all times.

---

### 4.4 Custom Costmap 2D Plugin Architecture

Both `global_costmap` (`map` frame, `2 Hz`) and `local_costmap` (`odom` frame, `5 m × 5 m` rolling window, `10 Hz`) share `0.03 m` resolution, `track_unknown_space: true`, and three layers:

1. **`RollingStaticLayer`** (`local_costmap`; global uses standard `StaticLayer`)
   - Extends `StaticLayer` to report update bounds in the rolling window's `odom` frame rather than `map` coordinates, ensuring the local execution costmap always retains walls and user no-go zones even when the chassis blocks side/rear LiDAR rays.
2. **`TransientObstacleLayer`** (both costmaps)
   - Consumes `/rtabmap/navigation_obstacle_cloud` (`input_height_filtered: true`).
   - **Three-Rule Lifecycle**: Reported cells are marked immediately and held `hold_duration=0.30 s` across single-scan dropouts; cells stay remembered in `odom` for up to `memory_duration=30.0 s` and are cleared earlier only when a real LiDAR return beam passes through at obstacle height or a zero-return ray crosses the cell (protected by `memory_clear_min_height=-0.05 m` and `memory_clear_height_tolerance_above=0.10 m` to erase moving-person trails while preserving low dark obstacles).
   - Supports `pause_on_localization_correction: true` on the global costmap for handshake synchronization with `map_odom_smoother`.
3. **`InscribedRadiusInflationLayer`** (both costmaps)
   - Decouples the `253` inscribed-cost band (`inscribed_cost_radius: 0.10 m`) from the concave robot polygon used for hard collision checks, surrounded by a `0.30 m` soft-cost decay band (`inflation_radius: 0.40 m`, `cost_scaling_factor: 3.0`).

---

### 4.5 Global Planning, Local Control, and Shared Motion Cost

#### 1. Shared Motion Cost (`openflex_nav_core/motion_cost.hpp`)
Both `Se2Planner` and MPPI's `SharedMotionCostCritic` evaluate motion segments $(\Delta s, \Delta \theta)$ in **seconds** using the exact same `motion_cost` parameters so planning and tracking always agree on "slide vs. turn":

$$\text{cost} = \max\left(\frac{\Delta s}{v_{\text{allowed}}(\phi)},\ \frac{|\Delta \theta|}{\omega_{\text{yaw}}}\right) \cdot (1 + c_{\text{clearance}} + c_{\text{dir}}) + \frac{|\Delta \phi|}{\omega_{\text{realign}}} + c_{\text{blind}}$$

- Here $\phi$ is the travel direction relative to the chassis front, with `clear_angle_deg = visible_angle_deg = 90°`. Motion beyond `±90°` enters the rear LiDAR blind sector, incurring reduced speed (`0.10 m/s`) and an entry penalty (`blind_penalty = 10.0 s`), making in-place turns preferable except when backing out of dead ends.
- **Motion Modes**:
  - **`omni` (default)**: Heading is free; the robot may translate diagonally or sideways within the forward `±90°` perception sector.
  - **`heading_forward`**: Layers `nav2_heading_forward.yaml` on top of `nav2_mppi.yaml`, narrowing the forward cone to `±15°`, aligning planned poses along the travel tangent with in-place turns at sharp corners, and heavily penalizing crabbing in MPPI (`forward_crab_weight=30.0`) except within the final `0.10 m` of the goal.

#### 2. SE(2) Global Planner (`openflex_se2_planner/Se2Planner`)
- Computes an exact Euclidean distance transform (Felzenszwalb) for fast clearance lookup alongside exact concave-polygon collision checks (`openflex_nav_core`).
- Runs weighted A* (`heuristic_weight=1.1`) over a `32`-bin heading lattice (`0.10 m` / `0.05 m` step) using the shared motion cost and inflation-band penalty (`band_penalty=50.0 s/m`).
- Post-processes routes via inflation-aware any-angle shortcutting (`max_shortcut_deviation=0.10 m`) and uniform resampling (`0.05 m` / `0.10 rad`). If the requested goal is occupied, searches within `occupied_goal_search_radius=2.0 m` for the nearest reachable collision-free pose.

#### 3. Local Control: `RotationShimController` + `OpenFlex MPPI`
- **`openflex_rotation_shim_controller::RotationShimController`**: Wraps `FollowPath` (toggled via `strict_path_heading`), rotating in place before handoff when initial path heading error exceeds `45°` (`20°` in `heading_forward`), finishing final goal yaw after XY arrival (`rotate_to_goal_heading: true`), and backporting Nav2 Jazzy angular-braking logic.
- **`openflex_mppi_controller::MPPIController`** (`20 Hz`, `56` steps × `0.05 s` = `2.8 s` horizon, `1000` trajectories, `Omni` motion model):
  - Applies live `/speed_limit` ceilings directly to sampling bounds and dynamically scales sampling variance via `NoiseScaling` so low-speed (`0.15 m/s`) tracking does not induce steering-module chatter.
  - Integrates an acceleration-limited rollout predictor (`ax/ay=±0.30 m/s²`, `az=0.50 rad/s²`) matching `velocity_smoother.yaml`.
  - Clones an independent pure-omni `OmniFallback` controller at launch for collision escapes.
- **Six Custom MPPI Critics** (multi-threaded):
  - `FootprintObstaclesCritic`: Exact concave-polygon collision scoring backed by `LethalGridIndex` and `FastFootprintCost` (`critical_weight=50.0`, `collision_cost=10000.0`).
  - `SharedMotionCostCritic`: Applies the planner-shared motion time cost and soft clearance preference.
  - `SwerveFeasibilityCritic`: Simulates the four physical swerve modules (reusing `swerve_controller` actuation parameters and `module_speed_deadband=0.02 m/s`) to penalize infeasible steering transitions and deadband violations.
  - `TracedPathAlignCritic`: Path alignment critic with decision-snapshot occupancy diagnostics.
  - `LateralMotionCritic` & `PathOrientationCritic`: Optional crab-angle suppression and rotation-free translation heading alignment.

---

### 4.6 Behavior Tree Orchestration

Single-goal navigation runs `config/navigation/navigate_to_pose_replan_on_invalid.xml`, built from custom nodes in `openflex_nav_bt_nodes`:

1. **Outer Safety Decorators**:
   - `PauseOnManualOverride`: Pauses autonomous execution during manual driving and waits for standstill plus fresh odometry/costmap (`0.5 s`) before resuming.
   - `PauseOnLocalizationLoss`: Suspends navigation whenever localization is unhealthy and resumes cleanly once recovered.
2. **Hold and Retry (`HoldAndReplan`)**: When temporarily blocked with no valid route, holds still, publishes `/rtabmap/navigation_route_available=false`, and retries every `1.0 s` instead of aborting.
3. **Safety-Guard Replan Hook**: If `navigation_costmap_guard` raises a recovery event (`NavigationRecoveryEventPending`), immediately clears the path and replans from the current pose.
4. **Anti-Chatter Route Refresh (`RateController 1 Hz` + `PathMuchBetter`)**: Evaluates candidate routes at `1 Hz` and commits a replacement via `CommitPathCandidate` only when the goal changes, the remaining path fails `IsPathValid`, or the candidate improves total shared motion cost by more than `15%` (`min_improvement=0.15`).
5. **Follow Visualization & Retry**: `DisplayFollowedPath` publishes `/rtabmap/accepted_global_path`; follow failures trigger up to 2 replans. Multi-goal routes use `navigate_through_poses.xml` with `waypoint_follower` and `RemovePassedGoals`.

---

### 4.7 Command Arbitration and Defense-in-Depth Safety Pipeline

Autonomous and manual commands are conditioned independently before merging into a single shared safety exit:

```mermaid
flowchart LR
    MPPI["controller_server / behavior_server\n/rtabmap/cmd_vel_nav_mppi"] --> HF["navigation_heading_filter\nLow-Speed Heading LPF\n(Suppresses 0.15 m/s Swerve Swing)"]
    HF --> NVS["rtabmap_navigation_velocity_smoother\nNavigation Accel/Decel Smoother"]
    NVS --> LIM["navigation_speed_limiter\nLive Speed Cap + Blind-Sector Guard"]

    JOY["RViz / Teleop\n/cmd_vel"] --> MVS["rtabmap_manual_velocity_smoother\nIndependent Manual Smoother"]

    LIM --> ARB["command_arbiter\nManual Priority + Localization Interlock"]
    MVS --> ARB
    LOC["localization_monitor\n/rtabmap/localization_state"] -.-> ARB

    ARB -->|"/rtabmap/cmd_vel_selected"| COL["collision_monitor\nPolygonSlow (50% Speed)\nFootprintApproach (1.5s TTC)"]
    COL -->|"/rtabmap/cmd_vel_collision_checked"| GRD["navigation_costmap_guard\nSwept-Footprint Full-Braking Check\n(Local Costmap + Live Cloud)\n+ OverlapEscape"]
    GRD -->|"/rtabmap/cmd_vel_final"| BASE["swerve_drive_controller\nSwerve Base Execution"]
```

- **`navigation_heading_filter`**: Low-pass filters travel direction and yaw rate below `0.25 m/s` (`time_constant=0.50 s`) without reducing speed magnitude, eliminating 2–3 Hz steering swing from MPPI noise; transparently bypasses above `0.40 m/s`.
- **`navigation_speed_manager` & `navigation_speed_limiter`**: Propagates operator linear/angular ceilings from RViz `SpeedLimitsPanel` (default `0.15 m/s`, `0.50 rad/s`; range `0.10–1.00 m/s`) to `/speed_limit` and enforces hard post-smoothing and perception-sector limits.
- **`command_arbiter`**: Enforces strict manual priority (`/rtabmap/manual_override`) and zeroes navigation commands whenever localization is not healthy, while still allowing manual recovery driving.
- **`collision_monitor`**: Evaluates `/rtabmap/navigation_obstacle_cloud` against `PolygonSlow` (`4 cm` outer band, `50%` slowdown) and `FootprintApproach` (`1.5 s` time-to-collision scaling, `max_points=30` to ignore sparse flicker).
- **`navigation_costmap_guard` (Final Safety Barrier)**:
  - Closes the gap left by point-cloud-only Collision Monitor by simulating each outgoing command from measured velocity through response latency (`0.10 s`), command horizon, and full deceleration (`0.30 m/s²`) to a complete stop, checking the **swept concave polygon** against both `/local_costmap/costmap_raw` (including the static map and no-go zones) and live obstacle points.
  - Binary-searches for a safe scaled speed if the full command is unsafe, ramps cleanly to zero if blocked, requests BT replanning after `0.75 s` of blockage, and provides `OverlapEscape` to back/slide safely out of a minor stationary lethal overlap without deepening contact.

---

### 4.8 Runtime Transport and Visualization Tools

- **FastDDS Transport Profile** (`config/transport/fastdds_udp.xml` + `stack.py:dds_transport_actions()`): Forces `FASTDDS_BUILTIN_TRANSPORTS=UDPv4` (avoiding stale shared-memory port locks that can stall lifecycle services) and sets `212992`-byte send/receive socket buffers.
- **Decoupled Sensor Deployment Config** (`sensor_inventory.py`): Reads `~/.openflex/cameras_config.yaml` and `~/.openflex/lidar_config.yaml` directly and writes runtime Livox driver JSON into `${ROS_HOME:-~/.ros}/openflex_rtabmap/`.
- **RViz Panels & Footprint Tools**: `NavigationControlsPanel`, `SpeedLimitsPanel`, and `footprint_publisher` (rendering the green `body` and yellow `collision` outlines for live visual verification).

---

## 5. Configuration Directory Quick Reference

See [config/README.md](config/README.md) for per-file documentation:

- `config/mapping/`: Mapping profiles (`rtabmap_mapping.yaml`, `rtabmap_mapping_lidar.yaml`, `mapping_cloud_validator.yaml`).
- `config/localization/`: Relocalization and EKF configs (`rtabmap_localization.yaml`, `rtabmap_localization_lidar.yaml`, `ekf_navigation.yaml`).
- `config/perception/`: Self-filter, quality/radius filters, and unified obstacle confirmation (`global_obstacle_confirmation.yaml` owns the navigation dynamic obstacle height band `[-0.10, 1.50] m`).
- `config/navigation/`: Nav2 costmaps/planner/MPPI (`nav2_mppi.yaml`), heading-forward overlay (`nav2_heading_forward.yaml`), velocity smoothers, collision monitor, and behavior trees.
- `config/robot/`: Chassis polygon footprints (`robot_footprint.yaml`).
- `config/transport/`: FastDDS UDP socket buffer profile (`fastdds_udp.xml`).

---

## License

[Apache License, Version 2.0](https://www.apache.org/licenses/LICENSE-2.0) (Apache-2.0), as declared in [package.xml](package.xml).

## Contact Us

Chengdu Changshu Robot Co., Ltd.

| Contact | Information |
| --- | --- |
| Email | openarmrobot@gmail.com |
| Phone / WeChat | +86-17746530375 |
| Website | [openarmx.com](https://openarmx.com/) |
| Documentation | [docs.openarmx.com](http://docs.openarmx.com/) |
| Address | Tianjin Xiqing District, Daochao Robot Experience Base (City of Tomorrow), Tianjin Humanoid Robot Center |
| Contact person | Mr. Wang |
