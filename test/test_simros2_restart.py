# Copyright (c) 2026 Murilo Marques Marinho
#
#    This file is part of sas_robot_driver_coppeliasim.
#
#    sas_robot_driver_coppeliasim is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 2.1 of the License, or
#    (at your option) any later version.
#
#    sas_robot_driver_coppeliasim is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_robot_driver_coppeliasim.  If not, see <https://www.gnu.org/licenses/>.
"""Test that a simulation can be stopped and started again, in a process without any other node.

ROS can't start again while the process still has a C++ node of the previous time.
"""

import time

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from sas_robot_driver_coppeliasim import SimROS2Manager, SimROS2RobotManager


class FakeSim:
    """A robot with a single joint in the `sim` of CoppeliaSim. Each simulation has it at another position."""

    sceneobject_joint = 1

    def __init__(self, position):
        self.position = position

    def getObjectsInTree(self, handle, object_type):
        return [1]

    def getJointPosition(self, handle):
        return self.position

    def getJointVelocity(self, handle):
        return 0.0

    def getJointForce(self, handle):
        return 0.0

    def getJointTargetForce(self, handle):
        return 0.0

    def getJointInterval(self, handle):
        return False, [0.0, 1.0]


def test_simulation_can_be_restarted():
    rclpy.init()
    listener = Node("test_simros2_restart_listener")
    positions = []

    def store_position(msg: JointState):
        positions.append(msg.position[0])

    listener.create_subscription(JointState, "/sas_robot_driver_coppeliasim/Robot/get/joint_states",
                                 store_position, 1)

    for position in (1.0, 2.0, 3.0):
        sim = FakeSim(position)
        manager = SimROS2Manager(sim)
        manager.sys_call_init()
        node = manager.node
        assert node is not None
        manager.sys_call_init()
        assert manager.node is node, "A second call should do nothing"
        node.add_robot_manager(SimROS2RobotManager(
            topic_prefix="/Robot", rclcpp_node=manager.rclcpp_node, sim=sim, robot_base_handle=0))
        del node
        deadline = time.monotonic() + 15.0
        while position not in positions and time.monotonic() < deadline:
            manager.sys_call_actuation()
            manager.sys_call_sensing()
            try:
                rclpy.spin_once(listener, timeout_sec=0.01)
            except (KeyboardInterrupt, ExternalShutdownException):
                pass
        assert positions[-1:] == [position]

        manager.sys_call_cleanup()
        assert manager.node is None
        # The simulator may still call these
        manager.sys_call_actuation()
        manager.sys_call_sensing()
        manager.sys_call_cleanup()
