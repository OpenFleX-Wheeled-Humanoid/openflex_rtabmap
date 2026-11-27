#ifndef TRANSIENT_OBSTACLE_LAYER__TRANSIENT_OBSTACLE_LAYER_HPP_
#define TRANSIENT_OBSTACLE_LAYER__TRANSIENT_OBSTACLE_LAYER_HPP_

#include <mutex>
#include <string>
#include <vector>

#include "nav2_costmap_2d/costmap_layer.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/point_cloud2.hpp"
#include "std_msgs/msg/string.hpp"

#include "transient_obstacle_layer/obstacle_memory.hpp"
#include "transient_obstacle_layer/recent_obstacle_hold.hpp"

namespace transient_obstacle_layer
{

class TransientObstacleLayer : public nav2_costmap_2d::CostmapLayer
{
public:
  TransientObstacleLayer() = default;
  ~TransientObstacleLayer() override;

  void onInitialize() override;
  void activate() override;
  void deactivate() override;
  void reset() override;
  bool isClearable() override {return true;}
  void updateBounds(
    double robot_x, double robot_y, double robot_yaw,
    double * min_x, double * min_y, double * max_x, double * max_y) override;
  void updateCosts(
    nav2_costmap_2d::Costmap2D & master_grid,
    int min_i, int min_j, int max_i, int max_j) override;
  void matchSize() override;

private:
  struct WorldCell
  {
    double x;
    double y;
  };

  void cloudCallback(const sensor_msgs::msg::PointCloud2::SharedPtr message);
  void clearingCallback(const sensor_msgs::msg::PointCloud2::SharedPtr message);
  void noReturnClearingCallback(const sensor_msgs::msg::PointCloud2::SharedPtr message);
  bool toMemoryFrame(
    const sensor_msgs::msg::PointCloud2 & input, std::vector<MemoryPoint> & points,
    RobotPose & robot);
  void correctionRequestCallback(const std_msgs::msg::String::SharedPtr message);
  void localizationStateCallback(const std_msgs::msg::String::SharedPtr message);
  void createSubscription();
  bool pointIsValid(double x, double y, double z) const;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_subscription_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr clearing_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr correction_request_subscription_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr localization_subscription_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr correction_status_publisher_;
  rclcpp::CallbackGroup::SharedPtr callback_group_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr no_return_subscription_;
  std::string memory_no_return_clearing_topic_;
  std::string topic_;
  std::string memory_clearing_topic_;  // empty: the obstacle cloud's own rays clear memory
  std::string localization_state_topic_{"/rtabmap/localization_state"};
  std::string correction_request_topic_{"/rtabmap/localization_correction_request"};
  std::string correction_status_topic_{"/rtabmap/global_obstacle_layer_status"};
  bool pause_on_localization_correction_{false};
  bool correction_active_{false};
  bool waiting_for_clear_update_{false};
  bool waiting_for_cloud_{false};
  bool fresh_cloud_update_pending_{false};
  int correction_sequence_{0};
  bool input_height_filtered_{false};
  double min_obstacle_height_{-0.10};
  double max_obstacle_height_{2.5};
  double cloud_timeout_{0.50};
  double max_cloud_age_{0.45};
  unsigned char obstacle_cost_{nav2_costmap_2d::LETHAL_OBSTACLE};

  mutable std::mutex mutex_;
  std::vector<WorldCell> current_cells_;
  std::vector<WorldCell> previous_cells_;
  rclcpp::Time last_cloud_stamp_{0, 0, RCL_ROS_TIME};
  rclcpp::Time correction_resume_stamp_{0, 0, RCL_ROS_TIME};
  bool have_current_cloud_{false};

  ObstacleMemory memory_;
  RecentObstacleHold hold_;
  std::vector<MemoryCell> held_cells_;
  double hold_duration_{0.0};
  LocalizationMemoryGate localization_memory_gate_;
  std::vector<MemoryCell> remembered_cells_;
  MemoryParams memory_params_;
  std::string robot_frame_{"base_link"};
  std::string memory_frame_{"odom"};
};

}  // namespace transient_obstacle_layer

#endif  // TRANSIENT_OBSTACLE_LAYER__TRANSIENT_OBSTACLE_LAYER_HPP_
