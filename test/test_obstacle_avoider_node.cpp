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


// Component test of the obstacle_avoider node, started by test_obstacle_avoider.launch.py.
// This client plays the sensor (publishes on `range`) and checks what the node sends on
// `cmd_vel`. Every wait has a deadline: a missing node makes a test fail, not hang.
#include <gtest/gtest.h>

#include <chrono>
#include <functional>
#include <limits>
#include <memory>
#include <optional>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/range.hpp>

using geometry_msgs::msg::TwistStamped;
using sensor_msgs::msg::Range;
using namespace std::chrono_literals;

class ObstacleAvoiderNode : public ::testing::Test
{
public:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

protected:
  void SetUp() override
  {
    node_ = std::make_shared<rclcpp::Node>("obstacle_avoider_test");
    range_pub_ = node_->create_publisher<Range>("range", 10);
    cmd_sub_ = node_->create_subscription<TwistStamped>(
      "cmd_vel", 10, [this](TwistStamped::ConstSharedPtr msg) {last_cmd_ = *msg;});
    executor_.add_node(node_);
  }

  // Publishes `range` (nothing if empty) until `done` holds for the last command received,
  // or until the deadline. Returns whether `done` held.
  bool publish_until(
    std::optional<double> range, const std::function<bool(const TwistStamped &)> & done,
    std::chrono::seconds timeout = 10s)
  {
    const auto deadline = std::chrono::steady_clock::now() + timeout;
    while (std::chrono::steady_clock::now() < deadline) {
      if (range) {
        Range msg;
        msg.header.stamp = node_->now();
        msg.header.frame_id = "base_link";
        msg.min_range = 0.0;
        msg.max_range = 0.2;
        msg.range = static_cast<float>(*range);
        range_pub_->publish(msg);
      }
      executor_.spin_once(50ms);   // returns after one callback, or after 50 ms
      if (last_cmd_ && done(*last_cmd_)) {
        return true;
      }
    }
    return false;
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  rclcpp::Publisher<Range>::SharedPtr range_pub_;
  rclcpp::Subscription<TwistStamped>::SharedPtr cmd_sub_;
  std::optional<TwistStamped> last_cmd_;
};

namespace
{
constexpr double kInf = std::numeric_limits<double>::infinity();
bool forward(const TwistStamped & c) {return c.twist.linear.x > 0.0 && c.twist.angular.z == 0.0;}
bool backing_up(const TwistStamped & c) {return c.twist.linear.x < 0.0 && c.twist.angular.z > 0.0;}
bool stopped(const TwistStamped & c) {return c.twist.linear.x == 0.0 && c.twist.angular.z == 0.0;}
}  // namespace

TEST_F(ObstacleAvoiderNode, DrivesForwardWhenNothingInRange)
{
  EXPECT_TRUE(publish_until(kInf, forward));
  EXPECT_EQ(last_cmd_->header.frame_id, "base_link");
}

TEST_F(ObstacleAvoiderNode, BacksUpNearAnObstacle)
{
  EXPECT_TRUE(publish_until(0.1, backing_up));
}

TEST_F(ObstacleAvoiderNode, StopsWithoutSensorData)
{
  EXPECT_TRUE(publish_until(std::nullopt, stopped));
}

TEST_F(ObstacleAvoiderNode, StopsWhenTheSensorSendsOnlyNaN)
{
  EXPECT_TRUE(publish_until(std::numeric_limits<double>::quiet_NaN(), stopped));
}
