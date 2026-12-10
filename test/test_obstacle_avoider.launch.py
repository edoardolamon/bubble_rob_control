# Copyright 2026 University of Trento
#
# Redistribution and use in source and binary forms, with or without
# modification, are permitted provided that the following conditions are met:
#
#    * Redistributions of source code must retain the above copyright
#      notice, this list of conditions and the following disclaimer.
#
#    * Redistributions in binary form must reproduce the above copyright
#      notice, this list of conditions and the following disclaimer in the
#      documentation and/or other materials provided with the distribution.
#
#    * Neither the name of the University of Trento nor the names of its
#      contributors may be used to endorse or promote products derived from
#      this software without specific prior written permission.
#
# THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
# AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
# IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
# ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
# LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
# CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
# SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
# INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
# CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
# ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
# POSSIBILITY OF SUCH DAMAGE.


"""Component test: obstacle_avoider alone, checked by test_obstacle_avoider_node."""

import unittest

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest


@pytest.mark.launch_test
def generate_test_description():
    # the node under test, with a short back-up so that the tests run fast
    avoider = Node(
        package='bubble_rob_control', executable='obstacle_avoider',
        parameters=[{'reverse_time': 1.0}], output='screen')

    # the GTest client, built by CMake in test_binary_dir
    gtest = launch_testing.actions.GTest(
        path=PathJoinSubstitution(
            [LaunchConfiguration('test_binary_dir'), 'test_obstacle_avoider_node']),
        timeout=60.0, output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('test_binary_dir'),
        avoider,
        gtest,
        launch_testing.actions.ReadyToTest(),
    ]), {'gtest': gtest}


class TestGTestFinishes(unittest.TestCase):

    def test_wait_for_gtest(self, proc_info, gtest):
        proc_info.assertWaitForShutdown(process=gtest, timeout=60)


@launch_testing.post_shutdown_test()
class TestGTestPassed(unittest.TestCase):

    def test_gtest_exit_code(self, proc_info, gtest):
        launch_testing.asserts.assertExitCodes(proc_info, process=gtest)
