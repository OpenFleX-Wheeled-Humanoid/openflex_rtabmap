# OpenFlex RTAB-Map Navigation

English | [简体中文](README_ZH.md)

## Overview

`openflex_rtabmap` provides mapping, relocalization, and autonomous navigation for the OpenFlex swerve base. Use RTAB-Map with the MID-360 LiDAR and base RGB-D camera to build a map, then export a 2D occupancy map for Nav2. You can mark no-go areas before sending the robot to a single goal or along a route. Navigation supports camera-assisted or LiDAR-only relocalization.

## Before You Start

In the OpenFlex Control Center, use **Deployment Center > Lidar Configuration** to configure the MID-360. For the default mapping setup and camera-assisted navigation, enter the base camera serial number under **Camera Configuration**. If the **Navigation** page is unavailable, run **Workspace Build** in the Deployment Center, then reopen the Control Center. Both workflows read the same [sensor configuration files](config/README.md).

Enable the robot's CAN interfaces. Stop any running robot control, teleoperation, video streaming, and sensor previews before starting mapping or navigation.

## Use the OpenFlex Control Center

### Create a Map

1. Open **Navigation**, click **+** to create a map folder, and select it.
2. Click **Map**. In RViz, use **Swerve Base Control** to drive slowly through the area you want to map.
3. When finished, click **Stop** in the Control Center and wait for the map preview.

### Edit and Export the Map

1. Select the map and click **Edit**. Hold the left mouse button and drag to mark no-go areas. Adjust the brush size as needed.
2. Use **Eraser** to mark verified clear areas as traversable. Press **Ctrl+Z** to undo the last stroke. Hold the middle mouse button and drag to pan while editing.
3. Click **Export** while still in edit mode. Export a new map even if you did not add annotations. Wait for the confirmation that the map is ready for navigation.

### Navigate in RViz

1. Select an exported map. Choose **Omnidirectional** to allow sideways movement or **Heading Forward** to keep the chassis facing along the route.
2. Choose **Camera Mode** for camera and LiDAR relocalization or **LiDAR Mode** to run without the camera.
3. Click **Start Navigation**. In RViz, check that the robot's position and heading match the map before sending a goal.
4. For one destination, select **Single Goal** in the **Navigation** panel and use **Nav2 Goal** to set the destination and heading. For multiple destinations, select **Waypoints** or **Through Poses**, use **Nav2 Goal** to add targets in order, then click **Start Route**.
5. Use **Pause** and **Resume** to pause or continue a task. **Cancel** ends the task and keeps its target for retry. **Reset** clears the targets and keeps localization and navigation running. To end the navigation session, click **Stop** in the Control Center.

## Use Terminal Commands

### Create a Map

From the root of the built `openflex_ws` workspace, run the following in Bash. `MAPS_ROOT` points to the same map directory used by the Control Center. Reuse the same `MAP_ID` for all steps and choose a new ID for each new map.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
MAPS_ROOT="$(dirname "$PWD")/openflex_maps"
MAP_ID=map_cli_01

ros2 launch openflex_rtabmap mapping.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID"
```

Drive the robot with **Swerve Base Control** in RViz. When mapping is complete, press **Ctrl+C** in the launch terminal and wait for it to exit so RTAB-Map can close the database.

### Export and Edit the Map

With mapping stopped, run the export tool in the same terminal. It uses `rtabmap-export` from the sourced RTAB-Map installation.

```bash
ros2 launch openflex_rtabmap tools.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID" tool:=export
```

The occupancy grid is saved as `$MAPS_ROOT/$MAP_ID/export/$MAP_ID.yaml` and its matching PGM image. To use the built-in no-go brush and eraser, open the same map in the Control Center and follow **Edit and Export the Map** above. For manual editing, keep a separate copy of the PGM and its YAML, set the copied YAML's `image` field to the edited PGM, and preserve the image dimensions, resolution, and origin. Pass the edited YAML to navigation using `map_yaml:=/absolute/path/to/edited.yaml`.

Keep the RTAB-Map database at `$MAPS_ROOT/$MAP_ID/$MAP_ID.db` with the edited map. `map_yaml` selects the occupancy grid, and RTAB-Map still reads the database for relocalization.

### Start Navigation

```bash
ros2 launch openflex_rtabmap navigation.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID" \
  motion_mode:=omni sensor_mode:=camera exit_with_rviz:=true
```

Use `motion_mode:=heading_forward` to keep the chassis facing along the route, or `sensor_mode:=lidar` to navigate without starting the camera. Check the robot pose in RViz, then use the same **Nav2 Goal** and route controls described above. Press **Ctrl+C** in the launch terminal or close RViz to stop the session.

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
