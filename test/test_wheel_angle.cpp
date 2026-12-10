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


// Unit tests of angle_increment(), used by BubbleRobSystem::read() to unwrap the wheel angles.
#include <gtest/gtest.h>

#include <cmath>

#include "bubble_rob_control/wheel_angle.hpp"

using bubble_rob_control::angle_increment;

TEST(AngleIncrement, SmallStepIsUnchanged)
{
  EXPECT_NEAR(angle_increment(0.1, 0.2), 0.1, 1e-12);
  EXPECT_NEAR(angle_increment(0.2, 0.1), -0.1, 1e-12);
}

TEST(AngleIncrement, CrossingPiForwardIsSmallAndPositive)
{
  // 3.1 rad -> -3.1 rad: the wheel turned forward by 2π - 6.2 = 0.083 rad, not back by 6.2 rad
  EXPECT_NEAR(angle_increment(3.1, -3.1), 2.0 * M_PI - 6.2, 1e-12);
}

TEST(AngleIncrement, CrossingPiBackwardIsSmallAndNegative)
{
  EXPECT_NEAR(angle_increment(-3.1, 3.1), -(2.0 * M_PI - 6.2), 1e-12);
}

TEST(AngleIncrement, TwoTurnsAddUp)
{
  // a wheel turning 0.1 rad per reading, read as CoppeliaSim returns it: wrapped to [-π, π]
  const double step = 0.1;
  const int n = 130;   // 13 rad, more than two turns
  double last_raw = 0.0;
  double position = 0.0;
  for (int i = 1; i <= n; ++i) {
    const double raw = std::remainder(i * step, 2.0 * M_PI);
    position += angle_increment(last_raw, raw);
    last_raw = raw;
  }
  EXPECT_NEAR(position, n * step, 1e-9);
}
