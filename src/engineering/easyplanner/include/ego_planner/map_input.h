#pragma once
#include <ego_planner/local_map.h>
#include <ego_planner/field.h>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace ego_planner {
// Runs in the planner's single-threaded executor: the optimizer sees one atomic
// snapshot throughout each planning call. RViz independently subscribes.
class MapInput {
 public:
  MapInput(const rclcpp::Node::SharedPtr &node,const std::string &frame,const FieldConfig &field);
  LocalObstacleMap::Ptr map;
  bool fresh() const;
 private:
  rclcpp::Node::SharedPtr node_;
  std::string frame_,detail_{"Waiting for cloud and body pose"};
  double timeout_,pose_slop_,observation_range_,body_x_,body_y_,body_below_,body_above_,outline_floor_;
  std::deque<geometry_msgs::msg::PoseStamped> poses_;
  sensor_msgs::msg::PointCloud2::ConstSharedPtr pending_;
  std::unique_ptr<tf2_ros::Buffer> tf_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr raw_pub_,inflated_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr window_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  void update();
  void publish();
};
} // namespace ego_planner
