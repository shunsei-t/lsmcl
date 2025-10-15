#pragma once

#include <rclcpp/rclcpp.hpp>
#include "rclcpp/qos.hpp"
#include "rclcpp/clock.hpp"

#include <geometry_msgs/msg/pose_with_covariance_stamped.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <sensor_msgs/msg/laser_scan.hpp>
#include <visualization_msgs/msg/marker.hpp>

#include "tf2_ros/transform_broadcaster.h"
#include "tf2_ros/transform_listener.h"
#include "tf2_ros/buffer.h"
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <random>
#include <algorithm>
#include <numeric>
#include <vector>
#include <fstream>

using namespace std::chrono_literals;

struct Particle
{
  double x;
  double y;
  double yaw;
  double weight;
};

struct LineSegment {
  double x1, y1, x2, y2;
};

class LSMCL : public rclcpp::Node
{
public:
  LSMCL();
  void getParameters();
  void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg);
  void initialposeCallback(const geometry_msgs::msg::PoseWithCovarianceStamped::SharedPtr msg);
  void initialize(double x, double y, double yaw);
  void resampling();
  void observation();
  void publish_particles();
  void load_map();
  void publish_map_marker();
  double calc_weight(const Particle &pose, const sensor_msgs::msg::LaserScan::SharedPtr msg);
  double point_to_segment_dist(double px, double py, const LineSegment &seg);

private:
  // tf
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;


  // pubsub
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr sub_scan_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr sub_initialpose_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_particles_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr pub_map_;

  // パラメータ
  std::string map_file_;
  int num_particles_;
  double init_x_, init_y_, init_yaw_;
  double sigma_pos_, sigma_yaw_;
  double resample_threshold_;
  double laser_sigma_;
  int laser_skip_steps_;
  std::string base_tf_frame_;

  // パーティクル群
  std::vector<Particle> particles_;
  std::mt19937 gen_;

  bool is_initialize_{false};
  std::vector<LineSegment> map_segments_;

};
