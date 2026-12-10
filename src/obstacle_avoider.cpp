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


// Step 6 of the BubbleRob tutorial: drive forward, back up and turn when the nose sensor sees
// an obstacle. Not started by bubble_rob.launch.py: see the README for the remappings.
// The decisions are in AvoiderLogic (obstacle_avoider_logic.hpp), so they can be unit tested
// without ROS; this node only connects them to topics, parameters and the clock.
#include <chrono>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/range.hpp>

#include "bubble_rob_control/obstacle_avoider_logic.hpp"

using namespace std::chrono_literals;
using bubble_rob_control::AvoiderLogic;
using bubble_rob_control::AvoiderParams;

class ObstacleAvoider : public rclcpp::Node
{
public:
  ObstacleAvoider()
  : Node("obstacle_avoider"), logic_(read_parameters())
  {
    // TwistStamped, not Twist: diff_drive_controller on Humble subscribes to ~/cmd_vel with
    // use_stamped_vel = true (the default), and Jazzy accepts only TwistStamped.
    cmd_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("cmd_vel", 10);
    sensor_sub_ = create_subscription<sensor_msgs::msg::Range>(
      "range", 10,
      [this](sensor_msgs::msg::Range::ConstSharedPtr msg) {
        logic_.on_range(now().seconds(), msg->range, msg->min_range, msg->max_range);
      });
    timer_ = create_wall_timer(50ms, [this] {publish();});   // 20 Hz
  }

private:
  AvoiderParams read_parameters()
  {
    AvoiderParams p;
    p.forward_speed = declare_parameter("forward_speed", p.forward_speed);     // m/s
    p.reverse_speed = declare_parameter("reverse_speed", p.reverse_speed);     // m/s
    p.reverse_turn = declare_parameter("reverse_turn", p.reverse_turn);        // rad/s
    p.reverse_time = declare_parameter("reverse_time", p.reverse_time);        // s
    p.sensor_timeout = declare_parameter("sensor_timeout", p.sensor_timeout);  // s
    return p;
  }

  void publish()
  {
    const double t = now().seconds();
    if (logic_.sensor_timed_out(t)) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "No sensor data, stopping");
    }
    const auto v = logic_.command(t);

    geometry_msgs::msg::TwistStamped cmd;
    cmd.header.stamp = now();
    cmd.header.frame_id = "base_link";   // the velocities are expressed in the robot frame
    cmd.twist.linear.x = v.linear;
    cmd.twist.angular.z = v.angular;
    cmd_pub_->publish(cmd);
  }

  AvoiderLogic logic_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr cmd_pub_;
  rclcpp::Subscription<sensor_msgs::msg::Range>::SharedPtr sensor_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObstacleAvoider>());
  rclcpp::shutdown();
  return 0;
}
