# Configuration Reference

English | [简体中文](README_ZH.md)

The launch files read sensor settings from the Deployment Center by default. The base camera serial number comes from `cameras.base.serial_no` in `~/.openflex/cameras_config.yaml`. The host and MID-360 addresses come from `host_network.ip` and `lidars.mid360.device_ip` in `~/.openflex/lidar_config.yaml`. Restart the relevant launch after editing these settings. `~` refers to the current user's home directory.

The Livox driver uses JSON. At launch, the package combines the configured IP addresses with the driver's protocol ports and writes the resulting JSON to `$ROS_HOME/openflex_rtabmap/`, or `~/.ros/openflex_rtabmap/` when `ROS_HOME` is unset. The deployment YAML files provide input to this conversion. Camera resolution and frame rate, TF extrinsics, chassis dimensions, CAN channels, and localization and Nav2 parameters are managed by the launch files and the configuration below.

## `mapping/`

| File | Purpose |
| --- | --- |
| `rtabmap_mapping.yaml` | RTAB-Map mapping parameters for visual and LiDAR registration, memory, and the occupancy grid. |
| `rtabmap_mapping_lidar.yaml` | LiDAR-only mapping (`sensor_mode:=lidar`): ICP registration with visual features off; all other parameters match `rtabmap_mapping.yaml`. |
| `mapping_cloud_validator.yaml` | Applies temporal confirmation and input quality checks to the mapping point cloud to filter unstable obstacle candidates. |

## `localization/`

| File | Purpose |
| --- | --- |
| `rtabmap_localization.yaml` | Uses RGB-D place recognition to find candidates and Livox ICP to verify them. |
| `rtabmap_localization_lidar.yaml` | Uses Livox and ICP for localization without a camera. |
| `ekf_navigation.yaml` | Configures the `robot_localization` EKF to fuse wheel odometry and IMU measurements. |

## `navigation/`

| File | Purpose |
| --- | --- |
| `nav2_mppi.yaml` | Main Nav2 settings for the global and local costmaps, SE(2) planner, and MPPI controller. |
| `nav2_heading_forward.yaml` | Overrides the main Nav2 configuration in `heading_forward` mode. |
| `velocity_smoother.yaml` | Smooths navigation velocity commands and sets acceleration and deceleration limits. |
| `manual_velocity_smoother.yaml` | Sets separate smoothing parameters for manual `/cmd_vel` commands. |
| `collision_monitor.yaml` | Defines point cloud inputs and stop and slowdown zones for Collision Monitor. |
| `navigate_to_pose_replan_on_invalid.xml` | Nav2 behavior tree for a single goal, including replanning when the current path becomes invalid. |
| `navigate_through_poses.xml` | Nav2 behavior tree for navigating through multiple goals in RViz's **Through Poses** mode. |

## `perception/`

| File | Purpose |
| --- | --- |
| `self_cloud_filter.yaml` | Defines the chassis-shaped exclusion wedge for the mapping point cloud. |
| `cloud_quality_filter.yaml` | Sets Livox point cloud quality filters. |
| `radius_cloud_filter.yaml` | Sets the radius-neighbor filter and the maximum range for reflection noise filtering. |
| `safety_cloud_filter.yaml` | Sets height and distance limits for the navigation safety point cloud. |
| `global_obstacle_confirmation.yaml` | Confirms obstacles across frames and provides data to the global costmap. |

## `robot/`

| File | Purpose |
| --- | --- |
| `robot_footprint.yaml` | Defines the chassis outline, collision footprint, and Collision Monitor slowdown zone. Both Nav2 costmaps use the `collision` outline. |

After changing `collision`, copy the same outline into the global and local costmaps' `footprint` fields in [`nav2_mppi.yaml`](navigation/nav2_mppi.yaml). The navigation launch checks that all three outlines match.

The [footprint generator](../tools/fit_robot_footprint.py) derives the outlines from the `swerve_description` model. With ROS 2 and the workspace environment sourced, run `python3 tools/fit_robot_footprint.py` from the package root to preview the result. Add `--write` to update `robot_footprint.yaml`.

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
