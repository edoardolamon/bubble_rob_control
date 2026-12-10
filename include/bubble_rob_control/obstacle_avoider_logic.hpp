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


/// @file
/// @brief Decision logic of the obstacle_avoider node, without ROS.

#ifndef BUBBLE_ROB_CONTROL__OBSTACLE_AVOIDER_LOGIC_HPP_
#define BUBBLE_ROB_CONTROL__OBSTACLE_AVOIDER_LOGIC_HPP_

#include <cmath>
#include <limits>

namespace bubble_rob_control
{

/// @brief Parameters of the obstacle avoider; the defaults are those of the node.
struct AvoiderParams
{
  double forward_speed{0.28};     ///< forward velocity when the way is free [m/s]
  double reverse_speed{-0.105};   ///< velocity while backing up [m/s], negative
  double reverse_turn{0.35};      ///< yaw rate while backing up [rad/s]
  double reverse_time{3.0};       ///< how long to back up after an obstacle [s]
  double sensor_timeout{1.0};     ///< stop if no reading arrives for this long [s]
};

/// @brief Velocity command for the robot, in `base_link`.
struct Velocity
{
  double linear{0.0};    ///< forward velocity [m/s]
  double angular{0.0};   ///< yaw rate [rad/s]
};

/// @brief Drives forward, backs up while turning after an obstacle, stops without sensor data.
///
/// The caller passes the time, so the logic runs without a ROS clock: unit tests can step
/// through time exactly, with no sleeps.
class AvoiderLogic
{
public:
  /// @brief Creates the logic; it reports a timeout until the first reading arrives.
  /// @param[in] params speeds, times and timeout
  explicit AvoiderLogic(const AvoiderParams & params)
  : p_(params) {}

  /// @brief Processes one reading of the range sensor.
  /// @param[in] t time of the reading [s]
  /// @param[in] range measured distance [m]: `+inf` when nothing is detected, `-inf` when
  ///            the object is too close to measure, NaN for an invalid reading (REP 117)
  /// @param[in] min_range minimum valid distance [m]
  /// @param[in] max_range maximum valid distance [m]
  void on_range(double t, double range, double min_range, double max_range)
  {
    if (std::isnan(range)) {
      return;   // an invalid reading is not sensor data: it must not reset the timeout
    }
    last_sensor_ = t;
    // an obstacle is a reading in [min_range, max_range], or -inf: closer than measurable
    const bool obstacle = range == -std::numeric_limits<double>::infinity() ||
      (range >= min_range && range <= max_range);
    if (obstacle && !reversing(t)) {
      reverse_until_ = t + p_.reverse_time;
    }
  }

  /// @brief Checks whether the sensor went silent.
  /// @param[in] t current time [s]
  /// @return true if no valid reading arrived in the last `sensor_timeout` seconds
  bool sensor_timed_out(double t) const {return t - last_sensor_ > p_.sensor_timeout;}

  /// @brief Returns the velocity to send at time `t`.
  /// @param[in] t current time [s]
  /// @return zero on sensor timeout, the reverse velocity while backing up, otherwise
  ///         the forward velocity
  Velocity command(double t) const
  {
    if (sensor_timed_out(t)) {
      return {};   // no sensor data: fail safe, stop
    }
    if (reversing(t)) {
      return {p_.reverse_speed, p_.reverse_turn};
    }
    return {p_.forward_speed, 0.0};
  }

private:
  bool reversing(double t) const {return t < reverse_until_;}

  AvoiderParams p_;
  // times [s]; -inf: no reading yet, not backing up
  double last_sensor_{-std::numeric_limits<double>::infinity()};
  double reverse_until_{-std::numeric_limits<double>::infinity()};
};

}  // namespace bubble_rob_control

#endif  // BUBBLE_ROB_CONTROL__OBSTACLE_AVOIDER_LOGIC_HPP_
