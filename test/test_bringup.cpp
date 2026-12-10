// Copyright 2026 University of Trento
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
//    * Redistributions of source code must retain the above copyright
//      notice, this list of conditions and the following disclaimer.
//
//    * Redistributions in binary form must reproduce the above copyright
//      notice, this list of conditions and the following disclaimer in the
//      documentation and/or other materials provided with the distribution.
//
//    * Neither the name of the University of Trento nor the names of its
//      contributors may be used to endorse or promote products derived from
//      this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.


// Integration test of bubble_rob.launch.py, started by test_bringup.launch.py.
// It checks the whole chain: cmd_vel -> diff_drive_controller -> hardware -> joint_states,
// odometry and range. With hardware:=mock it needs no simulator; with hardware:=coppeliasim
// the same checks run against CoppeliaSim.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>
#include <optional>
#include <string>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <sensor_msgs/msg/range.hpp>

using geometry_msgs::msg::TwistStamped;
using nav_msgs::msg::Odometry;
using sensor_msgs::msg::JointState;
using sensor_msgs::msg::Range;
using namespace std::chrono_literals;

namespace
{
constexpr double kWheelRadius = 0.04;       // m, as in controllers.yaml
constexpr double kWheelSeparation = 0.20;   // m
constexpr double kVelocityTolerance = 0.25;   // rad/s, 10 % of the expected wheel velocity
}  // namespace

class Bringup : public ::testing::Test
{
public:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("bringup_test");
    cmd_pub_ = node_->create_publisher<TwistStamped>("/diff_drive_controller/cmd_vel", 10);
    joints_sub_ = node_->create_subscription<JointState>(
      "/joint_states", 10, [this](JointState::ConstSharedPtr m) {joints_ = *m;});
    odom_sub_ = node_->create_subscription<Odometry>(
      "/diff_drive_controller/odom", 10, [this](Odometry::ConstSharedPtr m) {odom_ = *m;});
    range_sub_ = node_->create_subscription<Range>(
      "/range_sensor_broadcaster/range", 10, [this](Range::ConstSharedPtr m) {range_ = *m;});
    executor_.add_node(node_);
  }

  // Publishes the command (if any) until `done` holds or the deadline expires. The first
  // test also waits here for the controllers to start, hence the long default timeout.
  bool command_until(
    std::optional<std::pair<double, double>> cmd, const std::function<bool()> & done,
    std::chrono::seconds timeout = 30s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (cmd) {
        TwistStamped msg;
        msg.header.stamp = node_->now();
        msg.header.frame_id = "base_link";
        msg.twist.linear.x = cmd->first;
        msg.twist.angular.z = cmd->second;
        cmd_pub_->publish(msg);
      }
      executor_.spin_once(50ms);
      if (done()) {
        return true;
      }
    }
    return false;
  }

  // velocity of one joint in the last /joint_states message, if present [rad/s]
  std::optional<double> wheel_velocity(const std::string & joint) const
  {
    if (!joints_) {
      return std::nullopt;
    }
    for (size_t i = 0; i < joints_->name.size() && i < joints_->velocity.size(); ++i) {
      if (joints_->name[i] == joint) {
        return joints_->velocity[i];
      }
    }
    return std::nullopt;
  }

  bool wheels_near(double left, double right) const
  {
    const auto l = wheel_velocity("left_wheel_joint");
    const auto r = wheel_velocity("right_wheel_joint");
    return l && r && std::abs(*l - left) < kVelocityTolerance &&
           std::abs(*r - right) < kVelocityTolerance;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Subscription<JointState>::SharedPtr joints_sub_;
  rclcpp::Subscription<Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<Range>::SharedPtr range_sub_;
  std::optional<JointState> joints_;
  std::optional<Odometry> odom_;
  std::optional<Range> range_;
};

TEST_F(Bringup, RangeSensorIsPublished)
{
  ASSERT_TRUE(command_until(std::nullopt, [this] {return range_.has_value();}));
  EXPECT_EQ(range_->header.frame_id, "base_link");
}

TEST_F(Bringup, ForwardCommandTurnsBothWheelsForward)
{
  const double v = 0.1;   // m/s
  const double wheel = v / kWheelRadius;   // 2.5 rad/s

  EXPECT_TRUE(command_until(std::make_pair(v, 0.0), [&] {return wheels_near(wheel, wheel);}));
}

TEST_F(Bringup, TurnCommandTurnsTheWheelsInOppositeDirections)
{
  const double w = 1.0;   // rad/s
  const double wheel = w * kWheelSeparation / 2.0 / kWheelRadius;   // 2.5 rad/s

  EXPECT_TRUE(command_until(std::make_pair(0.0, w), [&] {return wheels_near(-wheel, wheel);}));
}

TEST_F(Bringup, OdometryMovesAlongTheHeading)
{
  // wait for a first odometry message, then drive forward 5 cm from there
  ASSERT_TRUE(command_until(std::nullopt, [this] {return odom_.has_value();}));
  const auto start = odom_->pose.pose;
  const double yaw = 2.0 * std::atan2(start.orientation.z, start.orientation.w);
  // displacement from the start, split along and across the initial heading [m]
  const auto displacement = [&] {   // (along, across)
      const double dx = odom_->pose.pose.position.x - start.position.x;
      const double dy = odom_->pose.pose.position.y - start.position.y;
      return std::make_pair(
        dx * std::cos(yaw) + dy * std::sin(yaw),
        -dx * std::sin(yaw) + dy * std::cos(yaw));
    };

  EXPECT_TRUE(command_until(std::make_pair(0.1, 0.0), [&] {return displacement().first > 0.05;}));
  EXPECT_NEAR(displacement().second, 0.0, 0.01);
  EXPECT_GT(odom_->twist.twist.linear.x, 0.0);
}
