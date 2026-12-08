# 配置文件索引

[English](README.md) | 简体中文

各配置按功能分目录。设备选择默认直接读取部署中心的 `~/.openflex/cameras_config.yaml`（`cameras.base.serial_no`）和 `~/.openflex/lidar_config.yaml`（`host_network.ip`、`lidars.mid360.device_ip`）。无需在本目录再次填写；修改后重启相应 launch 生效。`~` 由当前用户主目录解析。

Livox 驱动要求 JSON；启动时用用户 YAML 中的主机/雷达 IP 和驱动协议端口生成 `${ROS_HOME:-~/.ros}/openflex_rtabmap/` 下的运行时 JSON，不向 `.openflex` 写入附加文件。两个用户 YAML 不能直接作为 ROS 节点的参数文件，需要本包的字段转换。包内旧 `sensors/sensor_inventory.yaml` 和 `sensors/MID360_config.json` 已移除，设备 SN/IP 不再保留第二份部署配置。

这里的“直接读取”指相机/雷达设备身份与网络配置。相机分辨率、帧率、TF 外参、底盘尺寸、CAN 通道、定位及 Nav2 算法参数仍由各自 launch 和以下配置管理。

## `mapping/`：建图

| 文件 | 功能 |
|---|---|
| `rtabmap_mapping.yaml` | RTAB-Map 建图参数，包括视觉/激光配准、记忆和占据栅格设置 |
| `rtabmap_mapping_lidar.yaml` | 纯雷达建图（`sensor_mode:=lidar`）：纯 ICP 配准、关闭视觉特征，其余参数与 `rtabmap_mapping.yaml` 相同 |
| `mapping_cloud_validator.yaml` | 建图点云的时序确认与输入质量门控，过滤不稳定的障碍候选 |

## `localization/`：定位与融合里程计

| 文件 | 功能 |
|---|---|
| `rtabmap_localization.yaml` | D435 RGB-D 加 Livox 的定位配置，使用视觉地点识别生成候选并由 ICP 验证 |
| `rtabmap_localization_lidar.yaml` | 纯 Livox/ICP 定位配置，不依赖相机输入 |
| `ekf_navigation.yaml` | robot_localization 的轮速/IMU EKF 参数，发布融合里程计 |

## `navigation/`：Nav2 控制与命令安全

| 文件 | 功能 |
|---|---|
| `nav2_mppi.yaml` | Nav2 全局/局部代价地图、SE(2) planner 和 MPPI 控制器的主参数 |
| `nav2_heading_forward.yaml` | `heading_forward` 模式覆盖层；默认 `omni` 模式不加载 |
| `velocity_smoother.yaml` | 导航速度平滑及加减速度限制 |
| `manual_velocity_smoother.yaml` | 手动 `/cmd_vel` 的独立速度平滑参数 |
| `collision_monitor.yaml` | Collision Monitor 的点云输入、停止区和减速区设置 |
| `navigate_to_pose_replan_on_invalid.xml` | Nav2 行为树；路径失效时触发重新规划 |
| `navigate_through_poses.xml` | RViz 的 **Through Poses** 模式使用的 Nav2 多目标导航行为树 |

## `perception/`：Livox 点云与障碍物处理

| 文件 | 功能 |
|---|---|
| `self_cloud_filter.yaml` | 建图点云的车体开口楔形自过滤范围 |
| `cloud_quality_filter.yaml` | Livox 点云质量过滤参数 |
| `radius_cloud_filter.yaml` | 半径邻域/反射噪声过滤参数 |
| `safety_cloud_filter.yaml` | 导航安全点云的高度和范围过滤参数 |
| `global_obstacle_confirmation.yaml` | 跨帧确认全局障碍物并生成代价地图输入 |

## `robot/`：底盘外形

| 文件 | 功能 |
|---|---|
| `robot_footprint.yaml` | 车体真实外形、碰撞外形和 Collision Monitor 减速区；Nav2 两张 costmap 使用其中的 `collision` 轮廓 |

修改 `collision` 后，将同一轮廓填入 [`nav2_mppi.yaml`](navigation/nav2_mppi.yaml) 的全局和局部代价地图的 `footprint` 字段。启动导航时会校验三处轮廓是否一致。

[底盘轮廓生成脚本](../tools/fit_robot_footprint.py)可从 `swerve_description` 的模型生成轮廓。在已加载 ROS 2 和工作空间环境的终端，从本包根目录运行 `python3 tools/fit_robot_footprint.py` 查看结果。加 `--write` 才会写入 `robot_footprint.yaml`。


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
