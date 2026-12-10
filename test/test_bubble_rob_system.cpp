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


// Tests of the BubbleRobSystem plugin without CoppeliaSim: the ResourceManager loads the
// plugin through pluginlib and calls on_init(), which reads the URDF but does not connect yet
// (the connection is opened in on_configure()).
#include <gtest/gtest.h>

#include <string>

#include <hardware_interface/resource_manager.hpp>
#include <ros2_control_test_assets/descriptions.hpp>

namespace
{
// A URDF with only the <ros2_control> tag changing between tests
std::string make_urdf(const std::string & hardware_params, const std::string & components)
{
  return std::string(ros2_control_test_assets::urdf_head) +
         R"(<ros2_control name="BubbleRobSystem" type="system">
              <hardware>
                <plugin>bubble_rob_control/BubbleRobSystem</plugin>)" + hardware_params +
         R"(
              </hardware>)" + components + R"(
            </ros2_control>)" +
         std::string(ros2_control_test_assets::urdf_tail);
}

std::string wheel(const std::string & name, const std::string & sim_path_param)
{
  return R"(<joint name=")" + name + R"(">)" + sim_path_param +
         R"(
              <command_interface name="velocity"/>
              <state_interface name="position"/>
              <state_interface name="velocity"/>
            </joint>)";
}

// the same components as urdf/bubble_rob.urdf.xacro
std::string robot()
{
  return wheel("left_wheel_joint", R"(<param name="sim_path">/bubbleRob/LeftMotor</param>)") +
         wheel("right_wheel_joint", R"(<param name="sim_path">/bubbleRob/RightMotor</param>)") +
         R"(<sensor name="sensing_nose">
       <param name="sim_path">/bubbleRob/SensingNose</param>
       <state_interface name="range"/>
     </sensor>)";
}
}  // namespace

TEST(BubbleRobSystem, ExportsTheInterfacesOfTheUrdf)
{
  hardware_interface::ResourceManager rm(make_urdf("", robot()));   // loads, calls on_init()

  EXPECT_TRUE(rm.command_interface_exists("left_wheel_joint/velocity"));
  EXPECT_TRUE(rm.command_interface_exists("right_wheel_joint/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("left_wheel_joint/position"));
  EXPECT_TRUE(rm.state_interface_exists("left_wheel_joint/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("right_wheel_joint/position"));
  EXPECT_TRUE(rm.state_interface_exists("right_wheel_joint/velocity"));
  EXPECT_TRUE(rm.state_interface_exists("sensing_nose/range"));
  EXPECT_EQ(rm.command_interface_keys().size(), 2u);
  EXPECT_EQ(rm.state_interface_keys().size(), 5u);
}

TEST(BubbleRobSystem, RejectsJointWithoutSimPath)
{
  const auto urdf = make_urdf(
    "", wheel("left_wheel_joint", "") +
    wheel("right_wheel_joint", R"(<param name="sim_path">/bubbleRob/RightMotor</param>)"));

  EXPECT_THROW(hardware_interface::ResourceManager rm(urdf), std::exception);
}

TEST(BubbleRobSystem, RejectsPositionCommandInterface)
{
  const auto urdf = make_urdf(
    "",
    R"(<joint name="left_wheel_joint">
             <param name="sim_path">/bubbleRob/LeftMotor</param>
             <command_interface name="position"/>
             <state_interface name="position"/>
           </joint>)");

  EXPECT_THROW(hardware_interface::ResourceManager rm(urdf), std::exception);
}

TEST(BubbleRobSystem, RejectsMalformedPort)
{
  const auto urdf = make_urdf(R"(<param name="port">abc</param>)", robot());

  EXPECT_THROW(hardware_interface::ResourceManager rm(urdf), std::exception);
}
