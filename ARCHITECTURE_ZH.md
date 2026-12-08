# OpenFlex RTAB-Map 系统架构与算法详解

[English](ARCHITECTURE.md) | 简体中文

> 本文档面向研发与集成工程师，系统阐述 `openflex_rtabmap` 的总体架构、包间依赖关系、数据流与 TF 树、核心算法实现以及纵深安全防护逻辑。快速上手与操作步骤请参见 [README_ZH.md](README_ZH.md)，各配置文件索引请参见 [config/README_ZH.md](config/README_ZH.md)。

---

## 1. 总体架构概述

`openflex_rtabmap` 是面向 OpenFlex 四转四驱舵轮底盘（Swerve Base）构建的一体化建图、重定位与自主导航功能包。它以官方 **RTAB-Map**（SLAM / 闭环 / 重定位）与 **Nav2**（规划 / 控制 / 安全监控）为底座，围绕舵轮全向运动特性、Livox MID-360 非重复扫描点云特性和室内安全运行需求，深度定制了感知预处理、三源里程计融合、SE(2) 全局规划、MPPI 全向控制、代价地图插件、行为树守卫与多级运动安全护栏。

### 1.1 系统分层架构

```mermaid
flowchart TB
    subgraph UI["人机交互与配置层"]
        GUI["openflex_gui\n控制中心导航页"]
        RVIZ["RViz2 + 自定义面板\nNavigationControls / SpeedLimits / SwerveBase"]
        CFG["~/.openflex/*.yaml\n相机/雷达部署配置"]
    end

    subgraph NAV["任务编排与规划控制层 (Nav2 + 自定义插件)"]
        BT["bt_navigator\n自定义 BT 守卫节点"]
        PLAN["planner_server\nSe2Planner (SE(2) 晶格 + 统一运动代价)"]
        CTRL["controller_server\nRotationShim + OpenFlex MPPI + 6 Critics"]
        CM["global_costmap / local_costmap\nRollingStatic + TransientObstacle + InscribedInflation"]
    end

    subgraph SAFE["命令仲裁与多级安全层"]
        HF["navigation_heading_filter\n低速航向滤波"]
        VS["velocity_smoother\n导航/手动双路独立平滑"]
        SL["navigation_speed_limiter\n实时限速与扇区限速"]
        ARB["command_arbiter\n手动优先 + 定位联锁"]
        COL["collision_monitor\n点云减速/接近防护"]
        GRD["navigation_costmap_guard\n全制动轨迹扫掠校验 + 重叠脱困"]
    end

    subgraph SLAM["定位与建图引擎层 (RTAB-Map + EKF)"]
        RTAB["rtabmap_slam / rtabmap\n建图 & 只读重定位"]
        SMO["map_odom_smoother\n中值滤波 + 里程计门控 + 阻尼平滑"]
        MON["localization_monitor / nav_lifecycle_gate\n定位健康状态机"]
        EKF["wheel_imu_ekf + navigation_sensor_covariance\n轮速 + 去偏IMU + 锚定ICP 三源融合"]
        ICP["rtabmap_odom / icp_odometry\nLiDAR 帧间里程计"]
    end

    subgraph PERC["点云感知与过滤层"]
        PRE["livox_preprocessor (C++)\n单订阅双输出: 去畸变/自过滤/质量滤波"]
        VAL["mapping_cloud_validator (C++)\n建图跨帧体素时序确认"]
        CONF["global_obstacle_confirmation (Py)\n统一高度带过滤 + 鬼影/邻域去噪 + 跨帧确认"]
    end

    subgraph HW["硬件驱动与底层控制层"]
        LIVOX["livox_ros_driver2\nMID-360 点云 & IMU"]
        CAM["realsense2_camera\nD435 RGB-D (相机模式)"]
        SWERVE["swerve_bringup / swerve_controller\nros2_control 舵轮执行与轮速里程计"]
        URDF["swerve_description\nURDF 与底盘几何唯一来源"]
    end

    GUI -->|"ros2 launch / policy.py"| SLAM
    GUI -->|"map_annotations / map_holes"| NAV
    CFG --> HW
    RVIZ <--> NAV
    RVIZ -->|"手动 /cmd_vel"| VS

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

## 2. 包与包之间的总体关系

`openflex_rtabmap` 将原先拆散的多个导航组件合并为一个 ROS 2 混合包（`ament_cmake` + `ament_cmake_python`），但严格复用工作空间内已有的硬件、底盘与界面包，不拷贝第三方或底盘驱动源码。

### 2.1 工作空间包依赖拓扑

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
    EXT_NAV2["nav2_* 全家桶"]
    EXT_EKF["robot_localization / imu_filter_madgwick"]
    EXT_CAM["realsense2_camera"]

    GUI -->|"调用 launch / 导入 policy, map_annotations, map_holes"| RTAB
    RTAB -->|"读取 chassis_version_6.0.yaml & URDF"| DESC
    RTAB -->|"复用并覆写 controllers_navigation.yaml"| BRING
    RTAB -->|"C++ 链接舵轮运动学模型 (SwerveFeasibilityCritic)"| SCTRL
    RTAB -->|"RViz 建图界面内嵌底盘摇杆"| PANEL
    RTAB -->|"订阅 CustomMsg & 生成运行时驱动 JSON"| LIVOX
    RTAB -->|"3D点云转2D激光 (可选AMCL)"| P2L
    RTAB --> EXT_RTAB
    RTAB --> EXT_NAV2
    RTAB --> EXT_EKF
    RTAB --> EXT_CAM
```

### 2.2 与同工作空间其他包的职责边界

| 关联包 | 关系方向 | 交互方式与职责边界 |
| --- | --- | --- |
| `openflex_gui` | 上层调用本包 | 控制中心“导航”页面直接导入 `openflex_rtabmap.policy`、`map_annotations`、`map_holes`，负责地图目录管理、模式选择弹窗、禁行画笔/橡皮擦编辑、建图后自动导出，并通过子进程拉起本包 `mapping.launch.py` / `navigation.launch.py` / `tools.launch.py`。 |
| `swerve_description` | 本包依赖 | 底盘几何参数的**唯一真值来源**：`hardware.launch.py`、`stack.py` 和 `tools/fit_robot_footprint.py` 直接读取 `config/chassis_version_6.0.yaml`（`wheel_radius=0.075`、`wheelbase=0.42`、`track_width=0.547`）和 `urdf/swerve.urdf.xacro`（`base_link` 精确离地 `0.17 m`）。 |
| `swerve_bringup` | 本包依赖 | `hardware.launch.py` 复用 `config/controllers_navigation.yaml`，在启动时将 `cmd_vel_topic` 重写为 `/rtabmap/cmd_vel_final` 并关闭 `enable_odom_tf`（改由本包里程计/EKF 发布 `odom -> base_link`）；`stack.py` 同时读取其中的舵轮限速/死区/转向率参数同步给 MPPI `SwerveFeasibilityCritic` 和 `navigation_costmap_guard`，确保规划、控制、护栏与实车执行采用同一套物理契约。 |
| `swerve_controller` | 编译/运行依赖 | 运行时作为 `ros2_control` 插件执行四轮转向与驱动；编译时 `openflex_mppi_critics` 链接其头文件，使 MPPI 在轨迹打分阶段精确模拟舵轮模块的转向与死区可行性。 |
| `swerve_base_panel` | 运行依赖 | 在 `rviz/mapping.rviz` 中内嵌 **Swerve Base Control** 面板，建图时向 `/cmd_vel` 发送遥控速度指令。 |
| `livox_ros_driver2` | 编译/运行依赖 | `hardware.launch.py` 读取 `~/.openflex/lidar_config.yaml` 动态生成驱动 JSON 并启动 `livox_ros_driver2_node`（`xfer_format=1`，即 `CustomMsg`）；`livox_preprocessor` 直接订阅其原始逐点带时间戳与 Tag 的 `CustomMsg`。 |
| `pointcloud_to_laserscan` | 运行依赖 | 将 `/rtabmap/scan_cloud` 投影为 2D `/rtabmap/scan`（`[-0.10, 1.50] m`），供可选的 AMCL 回退模式及 `global_scan_localizer` 使用。 |

### 2.3 包内目标（C++ 库/节点 & Python 节点）清单

尽管在 ROS 2 中是一个包，`CMakeLists.txt` 仍按插件族导出独立的共享库，以便 `pluginlib` 和 `BehaviorTree.CPP` 按库名动态加载：

| 类别 | 目标名称 | 源文件 / 插件清单 | 核心职责 |
| --- | --- | --- | --- |
| **共享几何库** | `openflex_nav_geometry` | `src/openflex_nav_core/rectangle_collision.cpp` | 凹多边形精确碰撞与穿透深度计算；同时通过 `ctypes` 暴露给 Python (`openflex_rtabmap/nav_core/geometry.py`)。 |
| **感知 C++ 节点** | `livox_preprocessor`、`mapping_cloud_validator`、`pointcloud2_livox_filter` | `src/openflex_livox_preprocessor/` | Livox 原生去畸变与双路过滤、建图点云跨帧体素确认、离线/通用 PointCloud2 过滤工具。 |
| **全局规划插件** | `openflex_se2_search`、`openflex_se2_planner_plugin` | `plugins/nav2_core_plugins.xml` | `openflex_se2_planner/Se2Planner`：SE(2) 晶格全局路径规划与路径拉直。 |
| **控制器插件** | `openflex_mppi_controller`、`openflex_rotation_shim_controller` | `plugins/nav2_core_plugins.xml` | 改造版 MPPI 控制器（独立实时限速、加速度预测、噪声自适应缩放）与旋转对齐垫片控制器。 |
| **MPPI 评价器** | `openflex_mppi_execution_context`、`openflex_mppi_critics` | `plugins/mppi_critics_plugins.xml` | 6 个自定义 Critic 及线程局部执行上下文（见第 4.5 节）。 |
| **代价地图插件** | `openflex_costmap_layers`、`transient_obstacle_layer`、`openflex_mppi_inflation_layer` | `plugins/nav2_costmap_2d_plugins.xml` | `RollingStaticLayer`、`TransientObstacleLayer`、`InscribedRadiusInflationLayer`。 |
| **行为树插件** | `openflex_nav_bt_nodes` | `src/openflex_nav_bt_plugins/path_nodes.cpp` | 17 个自定义 BT 条件/动作/装饰器节点，提供手动接管暂停、定位丢失暂停、无路等待、防抖换路与恢复编排。 |
| **RViz 面板插件** | `openflex_navigation_rviz_panel` | `plugins/rviz_plugins.xml` | `NavigationControlsPanel`（单点/多点任务管理）与 `SpeedLimitsPanel`（实时线/角速度上限调节）。 |
| **Python 编排节点** | 14 个节点 | `openflex_rtabmap/*.py` | `imu_time_relay`、`odom_relay`、`navigation_sensor_covariance`、`map_odom_smoother`、`localization_monitor`、`nav_lifecycle_gate`、`global_scan_localizer`、`global_obstacle_confirmation`、`footprint_publisher`、`navigation_heading_filter`、`navigation_speed_manager`、`navigation_speed_limiter`、`command_arbiter`、`navigation_costmap_guard`。 |

---

## 3. 坐标系（TF 树）与核心 Topic 契约

### 3.1 建图模式 vs 导航模式 TF 树

两种模式下，TF 链路的**所有权分工**经过严格设计，避免多节点争抢同一段变换：

```text
【建图模式 mapping.launch.py】
map ──(rtabmap)──▶ odom ──(icp_odometry)──▶ base_link_stabilized ──(imu_to_tf)──▶ base_link ──(robot_state_publisher)──▶ mid360_link / d435_link / 4×wheels

【导航模式 navigation.launch.py（默认 RTAB-Map 定位）】
map ──(map_odom_smoother)──▶ odom ──(wheel_imu_ekf)──▶ base_link ──(robot_state_publisher)──▶ mid360_link / d435_link / 4×wheels
  注：rtabmap 在导航时 publish_tf=False，仅通过 /rtabmap/info 输出原始估计，由 map_odom_smoother 唯一发布平滑后的 map->odom；
      icp_odometry 在导航时 publish_tf=False，仅作为 EKF 第三输入源，由 wheel_imu_ekf 唯一发布 odom->base_link。
      当启用可选 AMCL 回退（use_amcl_localization:=true）时，map->odom 由 amcl 接管，map_odom_smoother 不启动。
```

### 3.2 关键几何与高度基准

- `base_link` 原点位于底盘中心，按 URDF（`chassis_height/2 + steering_link_height/2 + wheel_radius = 0.07 + 0.025 + 0.075`）精确离地 **`0.17 m`**（即地面位于 `z ≈ -0.17 m`）。
- Livox MID-360 在 `base_link` 中的安装位置约为 `(0.30, 0.0, 0.12)` m。
- 车体真实外轮廓（`body`）、碰撞外轮廓（`collision`，外扩 `3 cm`）与减速外轮廓（`slowdown`，再外扩 `4 cm`）由 `tools/fit_robot_footprint.py` 从 URDF 网格扫掠四轮转向包络生成并存于 `config/robot/robot_footprint.yaml`。启动导航时，`stack.py` 中的 `navigation_safety_contract()` 会强制校验 `local_costmap`、`global_costmap`、`robot_footprint.yaml` 三处轮廓、膨胀参数、加减速上限及障碍物高度过滤契约完全一致，不一致直接阻断启动。

### 3.3 核心 Topic 流转一览

| 阶段 | Topic | 发布者 | 主要订阅者 | 说明 |
| --- | --- | --- | --- | --- |
| 原始传感 | `/livox/lidar`、`CustomMsg` | `livox_ros_driver2` | `livox_preprocessor` | 原始逐点带偏移时间戳与 Tag 的 3D 点云（建图 8 Hz，导航 10 Hz） |
| 原始传感 | `/livox/imu` → `/rtabmap/imu_raw_aligned` → `/rtabmap/imu_filtered` | 驱动 → `imu_time_relay` → `imu_filter_madgwick` | `imu_to_tf`、`navigation_sensor_covariance` | 接收时钟对齐后经 Madgwick 滤波输出姿态与角速度 |
| 点云预处理 | `/rtabmap/scan_cloud_filtered` → `/rtabmap/scan_cloud` | `livox_preprocessor` → `mapping_cloud_validator` | `icp_odometry`、`rtabmap`、`pointcloud_to_laserscan` | 建图时经时序确认后送 RTAB-Map；导航时由预处理器直出 |
| 实时避障 | `/rtabmap/livox_safety` → `/rtabmap/navigation_obstacle_cloud` | `livox_preprocessor` → `global_obstacle_confirmation` | `local/global_costmap`、`collision_monitor`、`navigation_costmap_guard` | 导航统一高度过滤与跨帧确认后的唯一动态障碍物源 |
| 射线清除 | `/rtabmap/livox_no_return_clearing` | `livox_preprocessor` | `transient_obstacle_layer` | 导航时发布的无回波射线方向点云，用于主动清除已消失的记忆障碍 |
| 里程计 | `/odom` + `/rtabmap/odom_icp` → `/odom_fused` | 底盘 + `icp_odometry` → `navigation_sensor_covariance` → `wheel_imu_ekf` | `rtabmap`、`bt_navigator`、`controller_server`、`navigation_costmap_guard` | 导航低延迟三源融合局部里程计（Reliable QoS） |
| 全局定位 | `/rtabmap/info` → `/rtabmap/localization_state` | `rtabmap` → `map_odom_smoother` / `localization_monitor` | `command_arbiter`、`bt_navigator`、`nav_lifecycle_gate`、`transient_obstacle_layer` | 全局定位结果、平滑修正握手与定位健康状态 |
| 速度控制 | `/rtabmap/cmd_vel_nav_mppi` → `..._heading_filtered` → `..._smoothed` → `..._speed_limited` → `..._selected` → `..._collision_checked` → `/rtabmap/cmd_vel_final` | `controller_server` → 滤波 → 平滑 → 限速 → 仲裁 → 碰撞监控 → 代价地图护栏 | `swerve_drive_controller` | 完整的多级速度命令流水线 |

---

## 4. 核心算法与子系统逻辑详解

### 4.1 感知与点云预处理管线

#### 1. `livox_preprocessor`（单进程双分支原生 C++ 节点）
为避免重复订阅和时间戳错位，一个 C++ 节点单次接收 `/livox/lidar`（`CustomMsg`），在一次流水线中生成建图/定位视图与导航安全视图：
1. **逐点运动去畸变（Deskewing）**：按每个激光点在扫描周期内的微秒级偏移时间，在固定参考系下插值 TF（建图用 `base_link_stabilized`，导航用独立的 `odom` 帧，避免快速转向时近处物体被拉成径向拖尾），最终统一投影到扫描结束时刻的 `base_link`。
2. **Livox Tag 置信度过滤**（`livox_tag_filter.hpp`）：剔除低置信度、大气散射/多路径噪声点及保留位异常点。
3. **开口楔形车体自过滤**（`self_cloud_filter.yaml`）：在 `base_link` 下剔除向 `-X` 无限延伸的开口楔形区域，可靠遮蔽机身、立柱与后方盲区自反射。
4. **建图/定位分支**（`/rtabmap/scan_cloud(_filtered)`）：执行范围（`<= 30 m`）与粗高度（`[-1.0, 3.0] m`）裁剪、体素邻域支持滤波（`15 cm` 体素至少 1 个相邻体素有回波，去除远距孤立噪点）以及自适应半径滤波（`radius_cloud_filter.yaml`，仅作用于 `6 m` 内，远距墙面保留供 ICP 配准）。
5. **导航安全分支**（`/rtabmap/livox_safety` + `/rtabmap/livox_no_return_clearing`）：复用同一楔形自过滤与最小距离门控（`0.05 m`），保留未抽稀的障碍候选；导航模式下额外提取超量程无回波射线发布给代价地图，用于主动清除记忆障碍物。

#### 2. 建图跨帧确认（`mapping_cloud_validator`）
仅在建图时挂载于 `/rtabmap/scan_cloud_filtered` 与 `/rtabmap/scan_cloud` 之间：将 `6 m` 以内的点云变换到 `odom` 帧下，按 `0.20 m` 体素滑窗统计最近 `5` 帧（`history_size=5`），至少命中 `2` 帧（`min_hits=2`）才放行给 RTAB-Map，过滤建图过程中的偶发飞点与瞬时动态干扰，同时让 `icp_odometry` 继续消费未延迟的每帧点云。

#### 3. 导航动态障碍物统一确认（`global_obstacle_confirmation`）
这是导航期全局代价地图、局部代价地图、Collision Monitor 和 Costmap Guard 的**唯一障碍物前端**：
1. **统一 `base_link` 高度带过滤**：将点云按采集时刻 TF 变到 `base_link` 后，按 `min_height: -0.10 m`（离地 ~7 cm）至 `max_height: 1.50 m`（离地 ~1.67 m）裁切，一次过滤、全链路信任。
2. **近场暗色表面鬼影滤除**（`same_beam_ghost_mask`）：针对黑色箱体/深色物体在 `0.5 m` 内诱发的传感器前方虚假拖尾点，检查射线锥体（`0.15 m` 内 `20°/2 cm`，线性过渡到 `0.25 m` 处 `8°/5 cm`）后方是否存在真实表面支撑，将虚假近场鬼影剔除。
3. **分级半径邻域支持**（`graded_support_mask`）：按点到雷达的距离自适应设置搜索半径 $\text{clip}(0.05 \cdot r,\, 0.03,\, 0.40)$ m，并按距离分段要求最小邻居数（`0.5 m` 内 4 点、`4 m` 内 3 点、`6 m` 内 2 点、以外 1 点），兼顾近距抗鬼影与远距保实物的能力。
4. **径向条纹滤除与跨帧确认**：剔除 `2 m` 内的多路径径向飞线，随后在 `odom` 帧下以 `0.10 m` 体素 / `0.15 m` 匹配半径追踪历史，要求连续/近邻确认 `confirmation_frames=2` 帧，且排除距离静态底图障碍 `0.10 m` 以内的重复点，输出 `/rtabmap/navigation_obstacle_cloud`。

---

### 4.2 建图、导出与地图预处理全流程

1. **双建图模式与元数据持久化（`policy.py`）**
   - **相机模式**（`sensor_mode:=camera`，默认）：订阅 D435 对齐深度/彩色图像 + Livox 点云，使用 `rtabmap_mapping.yaml`（`Reg/Strategy=2` 视觉+ICP 联合配准），数据库同时保存视觉词袋与激光扫描，后续支持相机或纯雷达两种导航模式。
   - **纯雷达模式**（`sensor_mode:=lidar`）：不启动相机，使用 `rtabmap_mapping_lidar.yaml`（`Kp/MaxFeatures=-1`、`Reg/Strategy=1` 纯 ICP 配准，依赖空间邻近搜索 `RGBD/ProximityBySpace=true` + `RGBD/ProximityMaxGraphDepth=0` 闭环）。
   - 建图模式会写入 `<map_dir>/map_info.yaml`：`check_mapping_sensor_mode()` 阻止用不同模式续建同一数据库，`navigation_sensor_mode()` 在加载纯雷达地图时自动强制切换为纯雷达定位。
2. **2D 占据栅格生成（RTAB-Map）**
   - 固定采用激光点云构建 2D 占据栅格（`Grid/FromDepth=false`、`Grid/Sensor=0`、`Grid/3D=false`、`Grid/CellSize=0.05`、`Grid/RangeMax=12.0`）。
   - 关闭法向量分割（`Grid/NormalsSegmentation=false`），改用 `base_link` 下的纯高度阈值分割：`Grid/MaxGroundHeight='-0.10'`、`Grid/MaxObstacleHeight='1.5'`，防止矮凳等平坦低矮物体顶面被法向量分割误判为可通行地面。
3. **地图导出与离线编辑**
   - `tools.launch.py` / 控制中心调用 `export_commands()` 执行 `rtabmap-export --map --opt 2` 导出 2D 占据栅格（`.yaml` + `.pgm`）及激光点云/OctoMap（纯雷达地图自动跳过 RGB-D 点云与 Mesh）。
   - 控制中心通过 `map_annotations.py` 保存禁行画笔与橡皮擦编辑副本 `navigation/<map_id>_checked.yaml`。
4. **导航启动时空洞自动修补（`map_holes.py`）**
   - 由于导航严格禁止进入未知栅格（`allow_unknown=false`），而 RTAB-Map 导出的开阔地面偶有孤立未观测噪点，导航启动时 `navigation_map_yaml()` 会对被自由空间完全包围且连通面积 `<= 9` 格的孤立未知空洞在临时副本中填补为自由空间（不修改原始保存地图），边缘与墙体附近未知区域保持不动。

---

### 4.3 局部里程计融合与全局重定位架构

#### 1. 导航三源局部里程计融合（轮速 + IMU + LiDAR ICP）
`navigation.launch.py` 与 `localization.launch.py` 通过 `local_odometry_actions()` 组合三个节点构建抗打滑、不漂移、无跳变的 `/odom_fused`：
- **`icp_odometry`**（`use_lidar_odometry:=true` 时启用）：以 EKF 发布的 `odom` 帧作为运动初值（`guess_frame_id='odom'`），在 `Reg/Force3DoF=true` 下配准点云，发布 `/rtabmap/odom_icp`（`publish_tf=False`，丢跟后 `Odom/ResetCountdown=1` 自动重初始化）。
- **`navigation_sensor_covariance`**：
  - 轮速与 IMU 调理：赋予保守协方差避免 EKF 过度信任打滑轮速，并通过 `StationaryGyroBiasEstimator` 在确认静止时实时扣除陀螺仪零偏。
  - **ICP 位姿锚定（`IcpPoseAnchor` + `PoseHistory`）**：按 ICP 扫描时间戳插值 `/odom_fused` 历史位姿，将相对原点起算（或重置归零）的 ICP 轨迹变换到 EKF `odom` 帧。若出现丢帧（协方差 `>= 1000`）、时间断档（`> 0.5 s`）或单步增量与 EKF 偏差超过 `5 cm` / `5°`，自动重锚定并经过 `5` 帧预热后再输出 `/rtabmap/odom_icp_navigation`（固定平面方差 `0.025`），保证 ICP 重置或野值绝不导致 `/odom_fused` 跳变。
- **`wheel_imu_ekf`**（`robot_localization/ekf_node` + `ekf_navigation.yaml`）：融合轮速速度、IMU 航向/角速度与锚定后的 ICP 绝对平面位姿 `[x, y, yaw]`，开启 `smooth_lagged_data: true`（`history_length: 1.0 s`）回溯修正扫描延迟，唯一输出 `odom -> base_link` 与 `/odom_fused`。

#### 2. 全局定位、抗跳变平滑与状态监控
- **RTAB-Map 只读定位**：加载数据库全部工作记忆节点（`Mem/IncrementalMemory=false`、`Mem/LocalizationReadOnly=true`、`Mem/InitWMWithAllNodes=true`），对保存的点云做一次加载期 `0.1 m` 体素抽稀（`Mem/LaserScanVoxelSize=0.1`）以加速全局邻近匹配；相机模式用视觉地点识别生成全局候选 + Livox ICP 几何验证（`Reg/Strategy=2`，`Icp/CorrespondenceRatio=0.3`、`Icp/MaxCorrespondenceDistance=0.75`、`Icp/MaxTranslation=1.0`），雷达模式纯 ICP 匹配（`Reg/Strategy=1`）。
- **`map_odom_smoother`（无跳变 `map -> odom` 发布器）**：订阅 `/rtabmap/info`，内置四重稳定机制：
  1. **中值滤波**（`RecentEstimateMedian`）：对最近 `8 s` 内最多 `5` 次被接受估计取 SE(2) 中值，消除开阔空间相邻节点间 20–50 cm 抖动。
  2. **里程计一致性门控**（`OdometryConsistencyGate`）：根据自上次可信定位以来的累计行驶里程和转角计算允许漂移包络；超出包络的跳变估计被暂扣（继续靠 EKF 维持），仅当连续 `5` 次一致估计且伴随真实运动（`>= 0.30 m` 或 `>= 15°`）时才确认为真重定位。
  3. **大修正屏障握手**（`CorrectionLayerHandshake`）：当待修正量超过 `0.25 m` 或 `8°` 时，通过 `/rtabmap/localization_correction_request` 与 `global_costmap` 的 `transient_obstacle_layer` 握手暂停动态层写入，待位姿平滑收敛并收到新一帧点云后再恢复，避免障碍物“残影”拖尾。
  4. **阻尼运动学收敛**（`advance_damped_se2`）：以 `30 Hz` 连续限速限加速度逼近目标 `map -> odom`（线速 `0.35 m/s`、角速 `25°/s`），消除 TF 瞬移对规划器与控制器的冲击。
- **`localization_monitor` & `nav_lifecycle_gate`**：综合 TF 时效、里程计与点云新鲜度、定位匹配状态发布 `/rtabmap/localization_state`（支持在短时定位空窗期由 EKF 接管最多 `8.0 m` 行驶距离）。`nav_lifecycle_gate` 发布导航可用性标志而不反复停启 Nav2 生命周期节点，确保 RViz 随时可替换/取消目标。

---

### 4.4 代价地图插件体系（Costmap 2D）

全局代价地图（`map` 帧，`2 Hz`）与局部代价地图（`odom` 帧，`5 m × 5 m` 滚动窗口，`10 Hz`）统一分辨率 **`0.03 m`**，严格关闭未知空间通行（`track_unknown_space: true`），均按以下三层叠加：

1. **`RollingStaticLayer`**（`local_costmap` 专用，全局用 `nav2_costmap_2d::StaticLayer`）
   - 继承官方 `StaticLayer`，修正 Nav2 Humble 在 `odom` 滚动窗口下静态层更新边界按 `map` 坐标上报的问题，使局部代价地图也能始终看见静态底图中的墙体与人工禁行区，防止车体侧后方遮挡雷达时 MPPI 切入静态障碍。
2. **`TransientObstacleLayer`**（全局 & 局部共用）
   - 消费已统一高度过滤的 `/rtabmap/navigation_obstacle_cloud`（`input_height_filtered: true`）。
   - **三级生命周期规则**：新确认障碍立刻标记并记入 `odom` 帧记忆；单帧漏检保持 `hold_duration=0.30 s` 防闪烁；离开视野后记忆维持 `memory_duration=30.0 s`，仅在超过 30 s 或被后续真实穿透射线/无回波射线在障碍物对应高度穿过时才提前清除（贴地保护 `memory_clear_min_height=-0.05 m` 与顶部容差 `memory_clear_height_tolerance_above=0.10 m`，既能快速清除移动行人拖尾，又不会误删低矮黑色障碍物）。
   - 全局层支持 `pause_on_localization_correction: true`，响应 `map_odom_smoother` 的大修正暂停握手。
3. **`InscribedRadiusInflationLayer`**（全局 & 局部共用）
   - 将 Nav2 膨胀层中 `253`（内切致命区）半径与真实轮廓解耦：硬碰撞检查仍严格使用凹多边形 `footprint`，而软代价场使用独立可配的 `inscribed_cost_radius: 0.10 m`、`inflation_radius: 0.40 m`、`cost_scaling_factor: 3.0`，为全向底盘在狭窄通道留出精确的可通行裕度。

---

### 4.5 全局规划、局部控制与统一运动代价模型

#### 1. 统一运动代价模型（`openflex_nav_core/motion_cost.hpp`）
全局规划器（`Se2Planner`）与局部控制器（MPPI `SharedMotionCostCritic`）读取同一组 `motion_cost` 参数，均以**时间（秒）**为单位评估移动一段位移 $(\Delta s, \Delta \theta)$ 的代价：

$$\text{cost} = \max\left(\frac{\Delta s}{v_{\text{allowed}}(\phi)},\ \frac{|\Delta \theta|}{\omega_{\text{yaw}}}\right) \cdot (1 + c_{\text{clearance}} + c_{\text{dir}}) + \frac{|\Delta \phi|}{\omega_{\text{realign}}} + c_{\text{blind}}$$

- 其中 $\phi$ 是移动方向相对车头的夹角，`clear_angle_deg = visible_angle_deg = 90°`。前方 $\pm 90^\circ$ 为激光雷达可视扇区，后退进入盲区会触发限速（`0.10 m/s`）与高额惩罚（`blind_penalty = 10.0 s`），从而让规划与控制一致选择“优先在可视扇区内行驶或原地掉头，仅在死胡同倒车脱困”。
- **两种运动模式**：
  - **`omni`（全向模式，默认）**：车头朝向自由，允许在前方 $\pm 90^\circ$ 感知扇区内横移或斜行。
  - **`heading_forward`（朝前模式）**：叠加 `nav2_heading_forward.yaml`，将允许偏航锥缩窄至 `±15°`，规划路径强制朝向行进切线、急弯处原地转向，MPPI 对横移（crabbing）施加高额惩罚（`forward_crab_weight=30.0`），仅在距终点最后 `0.10 m` 放开微调。

#### 2. SE(2) 全局规划器（`openflex_se2_planner/Se2Planner`）
- **精确碰撞与距离场**：先用 Felzenszwalb 精确欧氏距离变换计算障碍距离场，再结合凹多边形精确碰撞库（`openflex_nav_core`）做快速排斥与精确多边形校验。
- **32 朝向晶格搜索**：在 $(x, y, \theta)$ 三维空间（`heading_bins=32`，步长 `0.10 m` / 精细 `0.05 m`）以加权 A*（`heuristic_weight=1.1`）搜索最小时间代价路径，并对经过膨胀带施加 `band_penalty=50.0 s/m` 使路线自然居中。
- **后处理与容错**：执行受膨胀带约束的任意角度拉直（`max_shortcut_deviation=0.10 m`）与均匀重采样（`0.05 m` / `0.10 rad`）；若目标点被障碍占据，自动在 `occupied_goal_search_radius=2.0 m` 内寻找最近可达且容纳车体的替代位姿，避免直接报目标失败。

#### 3. 局部控制：`RotationShimController` + `OpenFlex MPPI`
- **`openflex_rotation_shim_controller::RotationShimController`**：作为 `FollowPath` 外层封装（由 `strict_path_heading` 开关控制），当初始路径航向偏差大于 `45°`（朝前模式 `20°`）时先原地对齐再移交 MPPI；到达 XY 目标容差后接管终点航向对齐（`rotate_to_goal_heading: true`），并回移植了 Nav2 Jazzy 的角减速制动模型避免过冲。
- **`openflex_mppi_controller::MPPIController`**（`20 Hz`，`56` 步 × `0.05 s` = `2.8 s` 预测视野，`1000` 条并行采样轨迹，`Omni` 模型）：
  - 订阅 `/speed_limit` 实时应用独立轴速度上限与 `NoiseScaling`（按当前限速比例动态缩放采样方差，解决低速 `0.15 m/s` 时固定大方差导致舵轮高频摆动的问题）。
  - 集成加速度限制预测模型（`ax/ay=±0.30 m/s²`，`az=0.50 rad/s²`），与下游 `velocity_smoother` 动力学匹配。
  - 启动时由 `stack.py` 克隆出独立纯全向配置 `OmniFallback` 供脱困使用。
- **6 个自定义 MPPI Critics**（多线程并行打分）：
  - `FootprintObstaclesCritic`：基于 `LethalGridIndex` 与 `FastFootprintCost` 对凹多边形全轨迹做精确硬碰撞判分（`critical_weight=50.0`、`collision_cost=10000.0`）。
  - `SharedMotionCostCritic`：与 `Se2Planner` 共享同一运动代价与软安全余量评估。
  - `SwerveFeasibilityCritic`：内嵌四轮舵轮运动学与硬件死区模型（`module_speed_deadband=0.02 m/s`、`max_wheel_speed=1.2`、`wheel_accel_limit=1.0`），对不可执行或剧烈切向转向的采样轨迹施加重罚。
  - `TracedPathAlignCritic`：带路径占据率诊断的轨迹对齐评价器。
  - `LateralMotionCritic` / `PathOrientationCritic`：分别用于横移角抑制与无旋转平移段朝向跟踪。

---

### 4.6 行为树（BehaviorTree）编排逻辑

单点导航默认执行 `config/navigation/navigate_to_pose_replan_on_invalid.xml`，由 `openflex_nav_bt_nodes` 提供的自定义节点串联核心安全与防抖逻辑：

1. **外层双暂停装饰器**：
   - `PauseOnManualOverride`：一旦检测到手动遥控接管，暂停自主跟踪并在手动松手后等待车辆静止且里程计/代价地图稳定（`0.5 s`）才恢复。
   - `PauseOnLocalizationLoss`：定位不可信时暂停导航，恢复后无缝衔接。
2. **无路等待重试（`HoldAndReplan`）**：当前被临时堵死无可用路径时不直接中止任务，而是原地驻停并按 `1.0 s` 周期重试规划，同时发布 `/rtabmap/navigation_route_available=false`。
3. **护卫触发即时重规划**：若 `navigation_costmap_guard` 发现路径被阻并触发恢复事件（`NavigationRecoveryEventPending`），立即清空旧路径并从当前位姿重新规划。
4. **防抖路径刷新（`RateController 1 Hz` + `PathMuchBetter`）**：每秒计算一次候选路径，仅当目标更新、当前剩余路径经 `IsPathValid` 校验失效、或新候选路径按共享运动代价提升超过 `15%`（`min_improvement=0.15`）时才通过 `CommitPathCandidate` 切换路径，避免在障碍边缘左右反复横跳。
5. **跟随可视化与失败恢复**：`DisplayFollowedPath` 发布当前实际跟踪的 `/rtabmap/accepted_global_path`；`FollowPath` 失败时触发重规划（最多重试 2 次）。多点连续路线使用 `navigate_through_poses.xml` 配合 `waypoint_follower` / `RemovePassedGoals` 执行。

---

### 4.7 命令仲裁与多级纵深安全防护链路

所有自主导航指令与手动遥控指令最终汇入同一套安全出口，任何单点异常都会被下游兜底拦停：

```mermaid
flowchart LR
    MPPI["controller_server / behavior_server\n/rtabmap/cmd_vel_nav_mppi"] --> HF["navigation_heading_filter\n低速航向低通滤波\n(抑制0.15 m/s舵轮抖动)"]
    HF --> NVS["rtabmap_navigation_velocity_smoother\n导航加减速平滑"]
    NVS --> LIM["navigation_speed_limiter\n面板实时限速 + 盲区扇区限速"]

    JOY["RViz / 遥控器\n/cmd_vel"] --> MVS["rtabmap_manual_velocity_smoother\n手动独立平滑"]

    LIM --> ARB["command_arbiter\n手动优先 + 定位联锁"]
    MVS --> ARB
    LOC["localization_monitor\n/rtabmap/localization_state"] -.-> ARB

    ARB -->|"/rtabmap/cmd_vel_selected"| COL["collision_monitor\nPolygonSlow (减速50%)\nFootprintApproach (1.5s TTC)"]
    COL -->|"/rtabmap/cmd_vel_collision_checked"| GRD["navigation_costmap_guard\n全制动扫掠多边形校验\n(局部代价地图含静态底图 + 实时点云)\n+ OverlapEscape 脱困"]
    GRD -->|"/rtabmap/cmd_vel_final"| BASE["swerve_drive_controller\n四轮舵轮底盘执行"]
```

- **`navigation_heading_filter`**：速度低于 `0.25 m/s` 时对平移方向和角速度做低通滤波（时间常数 `0.50 s`），只滤方向不减速度幅值，消除 MPPI 微小方向毛刺引起的四舵轮反复摆动；高速（`>= 0.40 m/s`）自动透明直通。
- **`navigation_speed_manager` & `navigation_speed_limiter`**：将 RViz `SpeedLimitsPanel` 的实时线/角速度上限（默认 `0.15 m/s`、`0.50 rad/s`，范围 `0.10–1.00 m/s`）同步发给 `/speed_limit`（让 MPPI 提前知晓）并在平滑后硬限幅，同时执行感知扇区速度护栏。
- **`command_arbiter`**：手动输入始终拥有最高优先级并触发 `/rtabmap/manual_override`；定位状态异常时自动切断导航指令输出零速，手动控制仍可用于人工移车。
- **`collision_monitor`**：基于 `/rtabmap/navigation_obstacle_cloud` 执行两级多边形检测——进入外扩 `4 cm` 的 `PolygonSlow` 减速至 `50%`，进入 `FootprintApproach`（`1.5 s` 预测碰撞时间，需 `>= 30` 点滤除偶发噪点）按 TTC 平滑减速直至刹停。
- **`navigation_costmap_guard`（最终安全护栏）**：
  - 弥补 Nav2 Collision Monitor 仅看实时点云、不看静态底图的盲区：对每条即将发往底盘的速度命令，从当前实测速度出发，计入响应延迟（`0.10 s`）、命令保持窗口与按最大减速度（`0.30 m/s²`）完全刹停的全过程，逐步积分并检查**扫掠凹多边形**是否触碰 `/local_costmap/costmap_raw`（含静态地图 + 禁行区 + 记忆障碍）或实时点云。
  - 若命令不安全，先二分搜索可安全执行的缩减速比例，仍不安全则平滑刹停并在持续受阻 `0.75 s` 后通知行为树重规划；若静止时已轻微重叠致命栅格，通过 `OverlapEscape` 探测不加深重叠且 `0.30 m` 内可脱出的直线逃生方向（优先倒车/侧移）协助脱困。

---

### 4.8 运行时通信与可视化工具

- **FastDDS 传输配置**（`config/transport/fastdds_udp.xml` + `stack.py:dds_transport_actions()`）：所有主 launch 均设置 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`（规避目标机共享内存端口锁死导致生命周期服务无响应）并配置 `212992` 字节收发 Socket 缓冲。
- **传感器配置解耦**（`sensor_inventory.py`）：统一读取控制中心部署配置的 `~/.openflex/cameras_config.yaml` 和 `~/.openflex/lidar_config.yaml`，运行时在 `${ROS_HOME:-~/.ros}/openflex_rtabmap/` 生成 Livox 驱动所需 JSON，不在源码包或 `.openflex` 留存冗余副本。
- **RViz 面板与轮廓工具**：`NavigationControlsPanel` 管理 Single Goal / Waypoints / Through Poses 与暂停/继续/取消/重置；`SpeedLimitsPanel` 实时调速；`footprint_publisher` 发布绿色真实外形与黄色碰撞外形供现场目视核对。

---

## 5. 配置文件与目录速查

详细的单文件说明请参见 [config/README_ZH.md](config/README_ZH.md)，核心目录划分如下：

- `config/mapping/`：建图核心参数（`rtabmap_mapping.yaml`、`rtabmap_mapping_lidar.yaml`、`mapping_cloud_validator.yaml`）。
- `config/localization/`：定位与 EKF 参数（`rtabmap_localization.yaml`、`rtabmap_localization_lidar.yaml`、`ekf_navigation.yaml`）。
- `config/perception/`：点云自过滤、质量滤波、半径滤波与导航障碍物统一确认参数（`global_obstacle_confirmation.yaml` 掌控导航动态障碍高度带 `[-0.10, 1.50] m`）。
- `config/navigation/`：Nav2 代价地图/规划器/MPPI 主参数（`nav2_mppi.yaml`）、朝前模式覆写（`nav2_heading_forward.yaml`）、双路速度平滑、碰撞监控及行为树 XML。
- `config/robot/`：底盘多边形轮廓定义（`robot_footprint.yaml`）。
- `config/transport/`：FastDDS UDP 缓冲配置（`fastdds_udp.xml`）。

---

## 许可证

本包的 [package.xml](package.xml) 声明使用 [Apache 许可证 2.0](https://www.apache.org/licenses/LICENSE-2.0)（Apache-2.0）。

## 联系我们

成都长数机器人有限公司

| 联系方式 | 信息 |
| --- | --- |
| 邮箱 | openarmrobot@gmail.com |
| 电话 / 微信 | +86-17746530375 |
| 官网 | [openarmx.com](https://openarmx.com/) |
| 文档 | [docs.openarmx.com](http://docs.openarmx.com/) |
| 地址 | 天津市西青区・稻潮机器人体验基地（明日之城）・天津市人形机器人中心 |
| 联系人 | 王先生 |
