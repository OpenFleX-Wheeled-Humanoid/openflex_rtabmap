cmake_minimum_required(VERSION 3.8)
project(openflex_rtabmap)

# One ROS 2 package for the whole WS5 RTAB-Map navigation stack.
# The former WS5 packages are kept as separate CMake targets (one shared
# library per pluginlib plugin family, plus the Livox executables), because
# Nav2/pluginlib/BehaviorTree load them by library name.

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
foreach(dep
    rclcpp rclcpp_action rclcpp_lifecycle pluginlib geometry_msgs nav_msgs sensor_msgs std_msgs std_srvs
    diagnostic_msgs visualization_msgs nav2_msgs tf2 tf2_ros tf2_geometry_msgs tf2_sensor_msgs
    angles nav2_core nav2_util nav2_costmap_2d nav2_controller nav2_mppi_controller
    behaviortree_cpp_v3 rviz_common rviz_default_plugins nav2_rviz_plugins
    xtensor livox_ros_driver2 swerve_controller)
  find_package(${dep} REQUIRED)
endforeach()
find_package(RTABMap REQUIRED COMPONENTS core)
find_package(Threads REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Widgets)

set(INC ${CMAKE_CURRENT_SOURCE_DIR}/include)

# ---------------------------------------------------------------- nav_core
# Shared collision/motion-cost geometry. Python (openflex_rtabmap.nav_core)
# calls this library through ctypes.
add_library(openflex_nav_geometry SHARED src/openflex_nav_core/rectangle_collision.cpp)
target_include_directories(openflex_nav_geometry PUBLIC ${INC})
target_compile_options(openflex_nav_geometry PRIVATE -O2)

# ------------------------------------------------------- livox preprocessor
add_executable(livox_preprocessor src/openflex_livox_preprocessor/livox_preprocessor.cpp)
target_include_directories(livox_preprocessor PRIVATE ${INC})
target_compile_options(livox_preprocessor PRIVATE -O3)
ament_target_dependencies(livox_preprocessor
  geometry_msgs livox_ros_driver2 rclcpp sensor_msgs std_msgs tf2 tf2_ros)
target_link_libraries(livox_preprocessor rtabmap::core)

add_executable(pointcloud2_livox_filter src/openflex_livox_preprocessor/pointcloud2_livox_filter.cpp)
target_include_directories(pointcloud2_livox_filter PRIVATE ${INC})
target_compile_options(pointcloud2_livox_filter PRIVATE -O3)
ament_target_dependencies(pointcloud2_livox_filter rclcpp sensor_msgs)
target_link_libraries(pointcloud2_livox_filter rtabmap::core)

add_executable(mapping_cloud_validator src/openflex_livox_preprocessor/mapping_cloud_validator.cpp)
target_compile_options(mapping_cloud_validator PRIVATE -O3)
ament_target_dependencies(mapping_cloud_validator geometry_msgs rclcpp sensor_msgs tf2 tf2_ros)

# ---------------------------------------------------------- MPPI critics
# Execution context shared by the controller and the critics (one TLS slot).
add_library(openflex_mppi_execution_context SHARED src/openflex_mppi_critics/execution_context.cpp)
target_include_directories(openflex_mppi_execution_context PUBLIC ${INC})

add_library(openflex_mppi_critics SHARED
  src/openflex_mppi_critics/swerve_feasibility_critic.cpp
  src/openflex_mppi_critics/footprint_obstacles_critic.cpp
  src/openflex_mppi_critics/lateral_motion_critic.cpp
  src/openflex_mppi_critics/path_orientation_critic.cpp
  src/openflex_mppi_critics/traced_path_align_critic.cpp
  src/openflex_mppi_critics/shared_motion_cost_critic.cpp)
target_include_directories(openflex_mppi_critics PUBLIC ${INC})
target_compile_definitions(openflex_mppi_critics PUBLIC XTENSOR_USE_XSIMD)
target_compile_options(openflex_mppi_critics PUBLIC -mavx PRIVATE -O2)
ament_target_dependencies(openflex_mppi_critics
  diagnostic_msgs nav2_mppi_controller nav2_costmap_2d sensor_msgs pluginlib rclcpp swerve_controller)
target_link_libraries(openflex_mppi_critics Threads::Threads openflex_mppi_execution_context)

add_library(openflex_mppi_inflation_layer SHARED
  src/openflex_mppi_critics/inscribed_radius_inflation_layer.cpp)
target_include_directories(openflex_mppi_inflation_layer PRIVATE ${INC})
ament_target_dependencies(openflex_mppi_inflation_layer nav2_costmap_2d pluginlib rclcpp)

# ------------------------------------------------------- MPPI controller
add_library(openflex_mppi_controller SHARED src/openflex_mppi_controller/controller.cpp)
target_include_directories(openflex_mppi_controller PUBLIC ${INC})
target_compile_definitions(openflex_mppi_controller PUBLIC XTENSOR_USE_XSIMD)
target_compile_options(openflex_mppi_controller PUBLIC -mavx)
ament_target_dependencies(openflex_mppi_controller
  nav2_mppi_controller nav2_core nav2_util nav2_costmap_2d geometry_msgs nav_msgs
  visualization_msgs pluginlib rclcpp rclcpp_lifecycle tf2 tf2_ros tf2_geometry_msgs std_msgs xtensor)
target_link_libraries(openflex_mppi_controller openflex_mppi_execution_context)

# -------------------------------------------------- rotation shim controller
add_library(openflex_rotation_shim_controller SHARED
  src/openflex_rotation_shim_controller/rotation_shim_controller.cpp)
target_include_directories(openflex_rotation_shim_controller PUBLIC ${INC})
ament_target_dependencies(openflex_rotation_shim_controller
  nav2_core nav2_costmap_2d nav2_controller nav2_util pluginlib rclcpp rclcpp_lifecycle
  tf2 tf2_ros tf2_geometry_msgs angles geometry_msgs nav_msgs)

# ------------------------------------------------------------ SE(2) planner
add_library(openflex_se2_search SHARED src/openflex_se2_planner/se2_search.cpp)
target_include_directories(openflex_se2_search PUBLIC ${INC})
target_compile_options(openflex_se2_search PRIVATE -O2)
ament_target_dependencies(openflex_se2_search nav2_util)

add_library(openflex_se2_planner_plugin SHARED src/openflex_se2_planner/se2_planner.cpp)
target_compile_options(openflex_se2_planner_plugin PRIVATE -O2)
target_link_libraries(openflex_se2_planner_plugin openflex_se2_search)
ament_target_dependencies(openflex_se2_planner_plugin
  geometry_msgs nav2_core nav2_costmap_2d nav2_util nav_msgs pluginlib rclcpp rclcpp_lifecycle tf2_ros)

# ------------------------------------------------------------ costmap layers
add_library(openflex_costmap_layers SHARED src/openflex_costmap_layers/rolling_static_layer.cpp)
target_include_directories(openflex_costmap_layers PUBLIC ${INC})
ament_target_dependencies(openflex_costmap_layers nav2_costmap_2d pluginlib)

add_library(transient_obstacle_layer SHARED src/transient_obstacle_layer/transient_obstacle_layer.cpp)
target_include_directories(transient_obstacle_layer PUBLIC ${INC})
ament_target_dependencies(transient_obstacle_layer
  nav2_costmap_2d nav2_util pluginlib rclcpp rclcpp_lifecycle sensor_msgs std_msgs tf2_ros tf2_sensor_msgs)

# ------------------------------------------------------------------ BT nodes
# Loaded by bt_navigator through plugin_lib_names: openflex_nav_bt_nodes.
add_library(openflex_nav_bt_nodes SHARED src/openflex_nav_bt_plugins/path_nodes.cpp)
target_compile_definitions(openflex_nav_bt_nodes PRIVATE BT_PLUGIN_EXPORT)
target_include_directories(openflex_nav_bt_nodes PRIVATE ${INC})
ament_target_dependencies(openflex_nav_bt_nodes
  behaviortree_cpp_v3 geometry_msgs nav2_msgs nav_msgs rclcpp std_msgs std_srvs)

# ------------------------------------------------------------- RViz panel
set(CMAKE_AUTOMOC ON)
add_library(openflex_navigation_rviz_panel SHARED
  include/openflex_navigation_rviz_panel/navigation_panel.hpp
  include/openflex_navigation_rviz_panel/navigation_controls_panel.hpp
  src/openflex_navigation_rviz_panel/navigation_panel.cpp
  src/openflex_navigation_rviz_panel/navigation_controls_panel.cpp)
target_include_directories(openflex_navigation_rviz_panel PUBLIC ${INC})
ament_target_dependencies(openflex_navigation_rviz_panel
  pluginlib rclcpp rclcpp_action rviz_common nav2_rviz_plugins nav2_msgs std_msgs geometry_msgs)
target_link_libraries(openflex_navigation_rviz_panel Qt5::Core Qt5::Widgets)
set(CMAKE_AUTOMOC OFF)

# --------------------------------------------------------- plugin exports
pluginlib_export_plugin_description_file(nav2_core plugins/nav2_core_plugins.xml)
pluginlib_export_plugin_description_file(nav2_costmap_2d plugins/nav2_costmap_2d_plugins.xml)
pluginlib_export_plugin_description_file(nav2_mppi_controller plugins/mppi_critics_plugins.xml)
pluginlib_export_plugin_description_file(rviz_common plugins/rviz_plugins.xml)

install(TARGETS
  openflex_nav_geometry openflex_mppi_execution_context openflex_mppi_critics
  openflex_mppi_inflation_layer openflex_mppi_controller openflex_rotation_shim_controller
  openflex_se2_search openflex_se2_planner_plugin openflex_costmap_layers
  transient_obstacle_layer openflex_nav_bt_nodes openflex_navigation_rviz_panel
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS livox_preprocessor pointcloud2_livox_filter mapping_cloud_validator
  RUNTIME DESTINATION lib/${PROJECT_NAME})

# ------------------------------------------------------------ Python nodes
ament_python_install_package(${PROJECT_NAME})
set(PYTHON_NODES
  command_arbiter odom_relay navigation_sensor_covariance localization_monitor
  map_odom_smoother global_scan_localizer imu_time_relay footprint_publisher
  nav_lifecycle_gate navigation_speed_manager navigation_speed_limiter
  navigation_costmap_guard navigation_heading_filter global_obstacle_confirmation)
foreach(node ${PYTHON_NODES})
  set(script ${CMAKE_CURRENT_BINARY_DIR}/python_nodes/${node})
  file(WRITE ${script}
    "#!/usr/bin/env python3\nimport sys\nfrom openflex_rtabmap.${node} import main\nsys.exit(main())\n")
  install(PROGRAMS ${script} DESTINATION lib/${PROJECT_NAME})
endforeach()

install(DIRECTORY launch config rviz tools DESTINATION share/${PROJECT_NAME})

ament_package()
