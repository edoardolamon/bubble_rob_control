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


// Unit tests of AvoiderLogic: plain C++, no ROS. Time is passed in, so no test sleeps.
#include <gtest/gtest.h>

#include <limits>
#include <tuple>

#include "bubble_rob_control/obstacle_avoider_logic.hpp"

using bubble_rob_control::AvoiderLogic;
using bubble_rob_control::AvoiderParams;

namespace
{
constexpr double kMin = 0.0;   // min_range of the sensor [m]
constexpr double kMax = 0.2;   // max_range [m], as in config/controllers.yaml
constexpr double kInf = std::numeric_limits<double>::infinity();
constexpr double kNaN = std::numeric_limits<double>::quiet_NaN();
}  // namespace

TEST(AvoiderLogic, StopsBeforeFirstReading)
{
  const AvoiderLogic logic{AvoiderParams{}};    // arrange

  const auto v = logic.command(10.0);           // act

  EXPECT_DOUBLE_EQ(v.linear, 0.0);              // assert
  EXPECT_DOUBLE_EQ(v.angular, 0.0);
}

TEST(AvoiderLogic, DrivesForwardWhenNothingInRange)
{
  const AvoiderParams p;
  AvoiderLogic logic{p};

  logic.on_range(0.0, kInf, kMin, kMax);
  const auto v = logic.command(0.05);

  EXPECT_DOUBLE_EQ(v.linear, p.forward_speed);
  EXPECT_DOUBLE_EQ(v.angular, 0.0);
}

TEST(AvoiderLogic, BacksUpForReverseTimeThenDrivesForward)
{
  const AvoiderParams p;   // reverse_time = 3 s
  AvoiderLogic logic{p};

  logic.on_range(0.0, 0.1, kMin, kMax);    // obstacle at 0.1 m
  logic.on_range(2.9, kInf, kMin, kMax);   // obstacle gone, still backing up
  const auto during = logic.command(2.95);
  logic.on_range(3.05, kInf, kMin, kMax);
  const auto after = logic.command(3.05);

  EXPECT_DOUBLE_EQ(during.linear, p.reverse_speed);
  EXPECT_DOUBLE_EQ(during.angular, p.reverse_turn);
  EXPECT_DOUBLE_EQ(after.linear, p.forward_speed);
  EXPECT_DOUBLE_EQ(after.angular, 0.0);
}

TEST(AvoiderLogic, StopsWhenSensorGoesSilent)
{
  const AvoiderParams p;   // sensor_timeout = 1 s
  AvoiderLogic logic{p};

  logic.on_range(0.0, kInf, kMin, kMax);

  EXPECT_DOUBLE_EQ(logic.command(0.9).linear, p.forward_speed);   // within the timeout
  EXPECT_DOUBLE_EQ(logic.command(1.1).linear, 0.0);               // after it
}

TEST(AvoiderLogic, NaNReadingsDoNotKeepTheRobotGoing)
{
  const AvoiderParams p;
  AvoiderLogic logic{p};

  logic.on_range(0.0, kInf, kMin, kMax);   // last valid reading
  for (double t = 0.1; t < 1.2; t += 0.1) {
    logic.on_range(t, kNaN, kMin, kMax);   // broken sensor: NaN only
  }

  EXPECT_DOUBLE_EQ(logic.command(1.2).linear, 0.0);
}

// Parameter: (reading [m], whether the robot must start backing up)
using Reading = std::tuple<double, bool>;
class ObstacleDetection : public ::testing::TestWithParam<Reading> {};

TEST_P(ObstacleDetection, StartsBackingUpOnlyForObstacles)
{
  const auto [range, obstacle] = GetParam();
  AvoiderLogic logic{AvoiderParams{}};

  logic.on_range(0.0, range, kMin, kMax);
  const bool backing_up = logic.command(0.05).linear < 0.0;

  EXPECT_EQ(backing_up, obstacle);
}

INSTANTIATE_TEST_SUITE_P(
  Readings, ObstacleDetection,
  ::testing::Values(
    std::make_tuple(0.10, true),     // inside [min_range, max_range]
    std::make_tuple(kMin, true),     // on min_range
    std::make_tuple(kMax, true),     // on max_range
    std::make_tuple(0.25, false),    // beyond max_range
    std::make_tuple(kInf, false),    // +inf: nothing detected (REP 117)
    std::make_tuple(-kInf, true),    // -inf: too close to measure (REP 117)
    std::make_tuple(kNaN, false)));  // NaN: invalid reading
