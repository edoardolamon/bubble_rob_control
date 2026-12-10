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
/// @brief Unwrapping of the wheel angles read from CoppeliaSim.

#ifndef BUBBLE_ROB_CONTROL__WHEEL_ANGLE_HPP_
#define BUBBLE_ROB_CONTROL__WHEEL_ANGLE_HPP_

#include <cmath>

namespace bubble_rob_control
{

/// @brief Change of a wheel angle between two readings that wrap at ±π.
///
/// Add the result to the unwrapped position, so that it keeps growing past ±π.
/// @param[in] last_raw previous reading, in [-π, π] [rad]
/// @param[in] raw new reading, in [-π, π] [rad]
/// @return the shortest rotation from `last_raw` to `raw`, in [-π, π] [rad]; assumes the
///         wheel turns less than half a turn between two readings
inline double angle_increment(double last_raw, double raw)
{
  return std::remainder(raw - last_raw, 2.0 * M_PI);
}

}  // namespace bubble_rob_control

#endif  // BUBBLE_ROB_CONTROL__WHEEL_ANGLE_HPP_
