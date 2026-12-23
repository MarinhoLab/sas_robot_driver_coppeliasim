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
"""Checks that the scripts in a running CoppeliaSim scene publish everything, and that the robot and objects move."""

import argparse
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray

PREFIX = "/sas_robot_driver_coppeliasim"


class SceneCheck(Node):
    """Checks a running scene that has the scripts sas_robot_script.py and sas_object_script.py."""

    def __init__(self, robot: str, objects: list[str]):
        super().__init__("check_scene")
        self.q = np.empty(0)
        self.poses: dict[str, PoseStamped] = {}
        self.create_subscription(JointState, f"{PREFIX}/{robot}/get/joint_states", self._joint_states, 1)
        self.q_publisher = self.create_publisher(
            Float64MultiArray, f"{PREFIX}/{robot}/set/target_joint_positions", 1)
        self.pose_publishers = {}
        for name in objects:
            self.create_subscription(PoseStamped, f"{PREFIX}/object/{name}/get/pose", self._pose_of(name), 1)
            self.pose_publishers[name] = self.create_publisher(PoseStamped, f"{PREFIX}/object/{name}/set/pose", 1)

    def _joint_states(self, msg: JointState):
        self.q = np.array(msg.position)

    def _pose_of(self, name: str):
        def callback(msg: PoseStamped):
            self.poses[name] = msg
        return callback

    def wait_for(self, what: str, condition, timeout: float, action=None):
        """Wait until condition() is true, and call action() in the meantime."""
        start = time.monotonic()
        try:
            while not condition() and time.monotonic() - start < timeout:
                if action is not None:
                    action()
                rclpy.spin_once(self, timeout_sec=0.02)
        except (KeyboardInterrupt, ExternalShutdownException):
            pass
        if not condition():
            raise TimeoutError(f"{what}: not after {time.monotonic() - start:.0f} s")
        self.get_logger().info(f"{what}: after {time.monotonic() - start:.1f} s")


def check(node: SceneCheck, robot: str, joints: int, objects: list[str]):
    """Raise an exception if the scene does not publish everything, or does not move."""
    node.wait_for(f"{robot} publishes its joints", lambda: len(node.q) > 0, 120)
    for name in objects:
        node.wait_for(f"{name} publishes its pose", lambda name=name: name in node.poses, 20)
    if len(node.q) != joints:
        raise ValueError(f"{robot} has {len(node.q)} joints instead of {joints}")

    # Not +0.1, because that moves a UR3e that starts stretched out into the floor
    target = node.q - 0.1
    node.wait_for(f"{robot} moves to its target", lambda: np.allclose(node.q, target, atol=0.02), 20,
                  lambda: node.q_publisher.publish(Float64MultiArray(data=target.tolist())))

    for name in objects:
        if "/" in name:
            continue  # A part of a robot
        pose = node.poses[name]
        z = pose.pose.position.z + 0.05
        pose.pose.position.z = z
        node.pose_publishers[name].publish(pose)
        del node.poses[name]
        node.wait_for(f"{name} moves to its target",
                      lambda name=name, z=z: name in node.poses and abs(node.poses[name].pose.position.z - z) < 1e-3, 20,
                      lambda name=name, pose=pose: node.pose_publishers[name].publish(pose))


def main():
    parser = argparse.ArgumentParser(description=SceneCheck.__doc__)
    parser.add_argument("robot", help="name of the robot in the scene")
    parser.add_argument("joints", type=int, help="number of its joints")
    parser.add_argument("objects", nargs="*", help="objects with a pose. Those with a / are not moved")
    args = parser.parse_args()

    rclpy.init()
    node = SceneCheck(args.robot, args.objects)
    try:
        check(node, args.robot, args.joints, args.objects)
    except (TimeoutError, ValueError) as e:
        print(f"FAILED: {e}")
        print("Joint positions:", node.q)
        if node.context.ok():
            print("Topics:", *sorted(name for name, _ in node.get_topic_names_and_types()), sep="\n  ")
        return 1
    print("The scene works")
    return 0


if __name__ == "__main__":
    sys.exit(main())
