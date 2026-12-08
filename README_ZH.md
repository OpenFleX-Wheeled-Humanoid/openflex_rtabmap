# OpenFlex RTAB-Map 导航

[English](README.md) | 简体中文

## 简介

`openflex_rtabmap` 为 OpenFlex 舵轮底盘提供建图、重定位和自主导航功能。RTAB-Map 使用 MID-360 激光雷达和底盘 RGB-D 相机建图，并可导出供 Nav2 使用的二维占据栅格地图。用户可以标注禁行区域，再发送单个目标或执行多点路线。导航支持相机辅助重定位和纯雷达重定位。

## 开始前

在 OpenFlex 控制中心的 **部署中心**，通过 **雷达配置** 配置 MID-360。使用默认建图配置或相机导航模式时，通过 **相机配置** 填写底盘相机序列号。如果 **导航** 页面提示功能不可用，先在部署中心执行 **工作空间编译**，然后重新打开控制中心。控制中心和终端命令读取同一套[传感器配置文件](config/README_ZH.md)。

启用机器人 CAN 接口。启动建图或导航前，先停止正在运行的整机控制、遥操作、图传和传感器预览。

## 通过 OpenFlex 控制中心使用

### 建图

1. 打开 **导航** 页面，点击 **＋** 创建地图文件夹，并选中这张地图。
2. 点击 **建图**，在弹出的窗口中选择建图模式，再点 **开始建图**：
   - **相机模式**：相机加雷达。建好的地图两种导航模式都能用。
   - **雷达模式**：只用雷达，不启动相机。雷达建的地图只能用 **雷达模式** 导航，导航时机器人要从建图起点附近启动，或在 RViz 中用 **2D Pose Estimate** 给出大致位姿。
3. 在 RViz 中使用 **Swerve Base Control** 操作底盘，低速走遍需要建图的区域。雷达模式下尽量走回已经建过的地方，便于闭环。
4. 建图完成后，回到控制中心点击 **停止**。地图预览生成后会自动导出，可以直接开启导航。已有的地图只能用原来的模式继续建图。

### 编辑并导出地图

1. 选中地图，点击 **编辑**。按住鼠标左键拖动，用画笔标记禁行区域。可按需调节画笔大小。
2. 使用 **橡皮擦** 把确认无障碍的区域标记为可通行。按 **Ctrl+Z** 撤销上一笔。编辑时可按住鼠标中键拖动地图。
3. 在编辑状态下点击 **导出** 保存标注。新地图在停止建图时已经自动导出过，只有编辑之后才需要再导出。

### 在 RViz 中导航

1. 选中已导出的地图，点击 **开启导航**，在弹出的窗口中选择导航模式（默认选中上次的选择）。
2. **运动方式**：选 **全向模式** 可允许底盘横移，选 **朝前模式** 可让车头沿路线方向行驶。**定位方式**：选 **相机模式** 使用相机和雷达重定位，或选 **雷达模式** 在不开启相机的情况下运行。雷达模式建的地图固定使用 **雷达模式** 导航。
3. 点击窗口中的 **开启导航**。在 RViz 中确认机器人位置和朝向与地图一致，再发送目标。
4. 单个目标可在 RViz 的 **Navigation** 面板选 **Single Goal**，再用 **Nav2 Goal** 设置目标位置和朝向。多个目标可选 **Waypoints** 或 **Through Poses**，用 **Nav2 Goal** 按顺序添加目标，再点击 **Start Route**。
5. **Pause** 和 **Resume** 用于暂停和继续任务。**Cancel** 取消当前任务并保留目标以便重试。**Reset** 清空目标，定位和导航仍继续运行。要结束本次导航，在控制中心点击 **停止**。

## 通过终端命令使用

### 建图

在已编译的 `openflex_ws` 工作空间根目录，用 Bash 执行以下命令。`MAPS_ROOT` 指向控制中心使用的地图目录。同一张地图的后续操作都使用同一个 `MAP_ID`，每次新建地图时换一个编号。

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
MAPS_ROOT="$(dirname "$PWD")/openflex_maps"
MAP_ID=map_cli_01

ros2 launch openflex_rtabmap mapping.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID"
```

加上 `sensor_mode:=lidar` 即为纯雷达建图，不启动相机。建图模式记录在 `$MAPS_ROOT/$MAP_ID/map_info.yaml`。已有的地图只能用原来的模式继续建图；雷达地图的导航和定位固定使用雷达模式。导出雷达地图时跳过 RGB-D 点云和网格，这两项需要相机深度图。

在 RViz 中使用 **Swerve Base Control** 操作底盘。建图完成后，在启动建图的终端按 **Ctrl+C**，等待进程退出并关闭 RTAB-Map 数据库。

### 导出并编辑地图

停止建图后，在同一个终端执行以下命令。它会调用当前 RTAB-Map 环境中的 `rtabmap-export`。

```bash
ros2 launch openflex_rtabmap tools.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID" tool:=export
```

占据栅格地图保存为 `$MAPS_ROOT/$MAP_ID/export/$MAP_ID.yaml` 和对应的 PGM 图像。需要使用禁行画笔和橡皮擦时，在控制中心选中同一张地图，按上面的 **编辑并导出地图** 操作。手动编辑时，将 PGM 和 YAML 另存一份，修改副本 YAML 的 `image` 字段使其指向编辑后的 PGM，并保持原有图像尺寸、分辨率和坐标原点。启动导航时，用 `map_yaml:=/absolute/path/to/edited.yaml` 指定编辑后的 YAML。

保留同一张地图的 RTAB-Map 数据库 `$MAPS_ROOT/$MAP_ID/$MAP_ID.db`。`map_yaml` 指定导航使用的占据栅格，RTAB-Map 重定位仍读取对应的数据库。

### 启动导航

```bash
ros2 launch openflex_rtabmap navigation.launch.py \
  maps_root:="$MAPS_ROOT" map_id:="$MAP_ID" \
  motion_mode:=omni sensor_mode:=camera exit_with_rviz:=true
```

朝前模式用 `motion_mode:=heading_forward`，纯雷达导航用 `sensor_mode:=lidar`。在 RViz 中确认机器人位姿后，按上面的导航步骤使用 **Nav2 Goal** 和路线控件。在终端按 **Ctrl+C** 或关闭 RViz 可结束导航。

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
