// Copyright 2025 Intelligent Robotics Lab
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.


#include <go2_driver/modules/go2_odometry.hpp>

#include <algorithm>
#include <array>
#include <cmath>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>


namespace go2_driver
{

Go2Odometry::Go2Odometry(const std::shared_ptr<rclcpp_lifecycle::LifecycleNode> & node)
: node_(node),
  tf_broadcaster_(node)
{
}

CallbackReturnT Go2Odometry::on_configure()
{
  rclcpp::QoS qos_profile(rclcpp::QoSInitialization::from_rmw(rmw_qos_profile_default));
  qos_profile.durability(RMW_QOS_POLICY_DURABILITY_TRANSIENT_LOCAL);

  odom_pub_ = node_->create_publisher<nav_msgs::msg::Odometry>("odom", qos_profile);

  RCLCPP_INFO(node_->get_logger(), "\033[1;34mOdometry module configured.\033[0m");

  return CallbackReturnT::SUCCESS;
}

CallbackReturnT Go2Odometry::on_activate()
{
  odom_pub_->on_activate();

  odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
    "/utlidar/robot_odom", 10,
    std::bind(&Go2Odometry::publish_odometry, this, std::placeholders::_1));

  if (!node_->has_parameter("base_height")) {
    node_->declare_parameter("base_height", base_height_);
  }
  base_height_ = node_->get_parameter("base_height").as_double();
  sport_sub_ = node_->create_subscription<unitree_go::msg::SportModeState>(
    "lf/sportmodestate", 10, [this](unitree_go::msg::SportModeState::ConstSharedPtr msg) {
      // Measured height of base_link over the floor: the feet, levelled with the body's tilt;
      // the two lowest are on the floor (a trot lifts two). body_height is only the target.
      constexpr double kFootRadius = 0.022;
      tf2::Matrix3x3 tilt;
      tilt.setRPY(msg->imu_state.rpy[0], msg->imu_state.rpy[1], 0.0);
      std::array<double, 4> z;
      for (std::size_t i = 0; i < 4; ++i) {
        const tf2::Vector3 foot(
          msg->foot_position_body[3 * i], msg->foot_position_body[3 * i + 1],
          msg->foot_position_body[3 * i + 2]);
        z[i] = (tilt * foot).z();
      }
      std::sort(z.begin(), z.end());
      const double height = kFootRadius - 0.5 * (z[0] + z[1]);
      if (std::isfinite(height) && height > 0.0 && height < 0.6) {
        base_height_ = height;
      } else if (msg->body_height > 0.0f) {
        base_height_ = msg->body_height;
      }
    });

  RCLCPP_INFO(node_->get_logger(), "\033[1;34mOdometry module activated.\033[0m");

  return CallbackReturnT::SUCCESS;
}

CallbackReturnT Go2Odometry::on_deactivate()
{
  odom_pub_->on_deactivate();

  odom_sub_.reset();
  sport_sub_.reset();

  RCLCPP_INFO(node_->get_logger(), "\033[1;34mOdometry module deactivated.\033[0m");

  return CallbackReturnT::SUCCESS;
}

CallbackReturnT Go2Odometry::on_cleanup()
{
  odom_pub_.reset();

  RCLCPP_INFO(node_->get_logger(), "\033[1;34mOdometry module cleaned up.\033[0m");

  return CallbackReturnT::SUCCESS;
}

void Go2Odometry::publish_odometry(const nav_msgs::msg::Odometry::SharedPtr msg)
{
  // The board's clock is not this computer's: stamp with ours, as the sensors here do.
  const rclcpp::Time stamp = node_->now();
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = stamp;
  transform.header.frame_id = "odom";
  transform.child_frame_id = "base_link";
  transform.transform.translation.x = msg->pose.pose.position.x;
  transform.transform.translation.y = msg->pose.pose.position.y;
  transform.transform.translation.z = msg->pose.pose.position.z;
  transform.transform.rotation.x = msg->pose.pose.orientation.x;
  transform.transform.rotation.y = msg->pose.pose.orientation.y;
  transform.transform.rotation.z = msg->pose.pose.orientation.z;
  transform.transform.rotation.w = msg->pose.pose.orientation.w;
  // base_footprint: on the floor under base_link, level (REP-105). The body pitches and
  // rolls as it walks; the footprint keeps only its yaw.
  const auto & o = msg->pose.pose.orientation;
  const tf2::Quaternion q(o.x, o.y, o.z, o.w);
  double roll, pitch, yaw;
  tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
  tf2::Quaternion tilt;
  tilt.setRPY(roll, pitch, 0.0);
  const tf2::Quaternion untilt = tilt.inverse();
  const tf2::Vector3 down = tf2::quatRotate(untilt, tf2::Vector3(0.0, 0.0, -base_height_));

  geometry_msgs::msg::TransformStamped footprint;
  footprint.header.stamp = stamp;
  footprint.header.frame_id = "base_link";
  footprint.child_frame_id = "base_footprint";
  footprint.transform.translation.x = down.x();
  footprint.transform.translation.y = down.y();
  footprint.transform.translation.z = down.z();
  footprint.transform.rotation.x = untilt.x();
  footprint.transform.rotation.y = untilt.y();
  footprint.transform.rotation.z = untilt.z();
  footprint.transform.rotation.w = untilt.w();

  tf_broadcaster_.sendTransform({transform, footprint});

  if (!odom_published_) {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = node_->now();
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.position.x = msg->pose.pose.position.x;
    odom.pose.pose.position.y = msg->pose.pose.position.y;
    odom.pose.pose.position.z = msg->pose.pose.position.z;
    odom.pose.pose.orientation.x = msg->pose.pose.orientation.x;
    odom.pose.pose.orientation.y = msg->pose.pose.orientation.y;
    odom.pose.pose.orientation.z = msg->pose.pose.orientation.z;
    odom.pose.pose.orientation.w = msg->pose.pose.orientation.w;
    odom_pub_->publish(odom);
    odom_published_ = true;
  }
}

}  // namespace go2_driver
