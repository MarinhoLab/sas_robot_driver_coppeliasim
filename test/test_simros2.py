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
"""Tests of the classes that connect CoppeliaSim with ROS 2, with a fake simulator."""

import math
import sys
import time

import numpy as np
import pytest
from geometry_msgs.msg import PoseStamped
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from sas_robot_driver import RobotDriverClient
from sas_robot_driver_coppeliasim import SimROS2Manager, SimROS2ObjectManager, SimROS2RobotManager

TIMEOUT = 15.0
ROBOT, OBJECT, OTHER_OBJECT = 10, 20, 21
JOINTS = [11, 12, 13]
FREE_JOINT = 13  # Not dynamically enabled


class FakeSim:
    """Has what the managers use of the `sim` of CoppeliaSim.

    The robot has a joint that goes from -170 to 170 degrees, one that goes from 0 to 90 degrees, and one without
    limits that is not dynamically enabled.
    """

    sceneobject_joint = 1
    jointmode_kinematic, jointmode_dynamic = 0, 5
    jointdynctrl_force, jointdynctrl_velocity, jointdynctrl_position = 1, 4, 8
    jointintparam_dynctrlmode, jointintparam_velocity_lock = 2020, 2030

    def __init__(self):
        self.position = dict(zip(JOINTS, (0.1, -0.2, 0.3), strict=True))
        self.velocity = dict(zip(JOINTS, (1.0, -2.0, 3.0), strict=True))
        self.force = dict(zip(JOINTS, (10.0, -20.0, 30.0), strict=True))
        self.target_position = {}
        self.target_velocity = {}
        # The maximum force, except in force control
        self.target_force = dict(zip(JOINTS, (100.0, 200.0, 300.0), strict=True))
        self.parameters = {}
        self.poses = {OBJECT: [1.0, 2.0, 3.0, 0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)],
                      OTHER_OBJECT: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0]}

    def getObjectsInTree(self, handle, object_type):
        assert (handle, object_type) == (ROBOT, 1)
        return JOINTS

    def getObjectAlias(self, handle, options):
        assert options == 1, "Only this option gives a name that is unique in the scene"
        return {OBJECT: "/Frame[1]/x", OTHER_OBJECT: "/Frame/xd"}[handle]

    def getJointPosition(self, handle):
        return self.position[handle]

    def getJointVelocity(self, handle):
        return self.velocity[handle]

    def getJointForce(self, handle):
        return self.force[handle]

    def getJointInterval(self, handle):
        """Return if the joint is cyclic, and its minimum and range. The maximum is the sum of both."""
        return {11: (False, [math.radians(-170), math.radians(340)]),
                12: (False, [0.0, math.radians(90)]),
                13: (True, [-math.pi, 2 * math.pi])}[handle]

    def getJointMode(self, handle):
        return (self.jointmode_kinematic if handle == FREE_JOINT else self.jointmode_dynamic), 0

    def getJointTargetForce(self, handle):
        return self.target_force[handle]

    def setJointTargetPosition(self, handle, value):
        self.target_position[handle] = value

    def setJointTargetVelocity(self, handle, value):
        self.target_velocity[handle] = value

    def setJointTargetForce(self, handle, value):
        self.target_force[handle] = value

    def setObjectInt32Param(self, handle, parameter, value):
        self.parameters[handle, parameter] = value

    def getObjectPose(self, handle):
        return self.poses[handle]

    def setObjectPose(self, handle, pose):
        self.poses[handle] = list(pose)

    def control_modes(self):
        """Return the control mode that was set in each joint."""
        return [self.parameters.get((handle, self.jointintparam_dynctrlmode)) for handle in JOINTS]


@pytest.fixture
def sim():
    return FakeSim()


@pytest.fixture(scope="module")
def initialized_manager():
    """Provide the one manager of this process, because ROS can't start again while a test still has a node."""
    manager = SimROS2Manager()
    manager.sys_call_init()
    assert manager.node is not None
    yield manager
    manager.sys_call_cleanup()


@pytest.fixture
def manager(initialized_manager):
    """Provide the manager without the robots and objects of other tests."""
    yield initialized_manager
    node = initialized_manager.node
    for object_manager in node.object_managers:
        node.destroy_publisher(object_manager.publisher)
        node.destroy_subscription(object_manager.subscriber)
    node.object_managers.clear()
    node.robot_managers.clear()


def add_robot(manager, sim, alias):
    """Do what a script does for its robot, and return a client that is connected with it."""
    manager.node.add_robot_manager(SimROS2RobotManager(
        topic_prefix=alias, rclcpp_node=manager.rclcpp_node, sim=sim, robot_base_handle=ROBOT))
    topic = f"/sas_robot_driver_coppeliasim{alias}".replace("[", "_").replace("]", "_")
    client = RobotDriverClient(manager.rclcpp_node, topic)
    step_until(manager, client.is_enabled)
    return client


def step_until(manager, predicate):
    """Simulate until something happens."""
    deadline = time.monotonic() + TIMEOUT
    while not predicate():
        assert time.monotonic() < deadline, "It did not happen in time"
        manager.sys_call_actuation()
        manager.sys_call_sensing()
        time.sleep(0.005)


@pytest.fixture
def robot(manager, sim, request):
    """Provide a client that is connected with a robot of the simulation."""
    return add_robot(manager, sim, "/" + "".join(c if c.isalnum() else "_" for c in request.node.name))


@pytest.fixture
def send_until(robot, manager):
    """Provide a function that sends targets to the robot until something happens."""
    def send_until(kind, values, predicate):
        def sent():
            getattr(robot, f"send_target_joint_{kind}")(values)
            return predicate()

        step_until(manager, sent)

    return send_until


def test_robot_state(robot):
    assert robot.get_joint_positions().tolist() == [0.1, -0.2, 0.3]
    assert robot.get_joint_velocities().tolist() == [1.0, -2.0, 3.0]
    # The simulator reports the force that acts on the joint, and the targets are the force that the joint applies
    assert robot.get_joint_forces().tolist() == [-10.0, 20.0, -30.0]


def test_robot_limits(robot):
    lower, upper = robot.get_joint_limits()
    assert np.degrees(lower[:2]) == pytest.approx([-170, 0])
    assert np.degrees(upper[:2]) == pytest.approx([170, 90])
    assert (lower[2], upper[2]) == (-sys.float_info.max, sys.float_info.max)


def test_nothing_moves_without_a_target(robot, manager, sim):
    for _ in range(10):
        manager.sys_call_actuation()
        manager.sys_call_sensing()
    assert (sim.target_position, sim.target_velocity, sim.parameters) == ({}, {}, {})
    assert list(sim.target_force.values()) == [100.0, 200.0, 300.0]


def test_target_positions(send_until, sim):
    send_until("positions", [0.4, 0.5, 0.6], lambda: list(sim.target_position.values()) == [0.4, 0.5, 0.6])
    assert sim.control_modes() == [sim.jointdynctrl_position, sim.jointdynctrl_position, None]
    assert list(sim.target_force.values()) == [100.0, 200.0, 300.0]


def test_target_velocities(send_until, sim):
    send_until("velocities", [0.4, 0.0, 0.6], lambda: list(sim.target_velocity.values()) == [0.4, 0.0, 0.6])
    assert sim.control_modes() == [sim.jointdynctrl_velocity, sim.jointdynctrl_velocity, None]
    # Without this, a joint with zero velocity would move under gravity
    assert [sim.parameters.get((h, sim.jointintparam_velocity_lock)) for h in JOINTS] == [1, 1, None]


@pytest.mark.parametrize("then", ["positions", "velocities"])
def test_target_forces_and_then_another_target(send_until, sim, then):
    send_until("forces", [4.0, -5.0, 6.0], lambda: list(sim.target_force.values()) == [4.0, -5.0, 6.0])
    assert sim.control_modes() == [sim.jointdynctrl_force, sim.jointdynctrl_force, None]

    # The simulator uses the target force as the maximum one in the other modes, so it has to be restored
    targets = {"positions": sim.target_position, "velocities": sim.target_velocity}[then]
    send_until(then, [0.4, 0.5, 0.6], lambda: list(targets.values()) == [0.4, 0.5, 0.6])
    assert list(sim.target_force.values()) == [100.0, 200.0, 300.0]


def test_targets_with_the_wrong_size(send_until, manager, sim):
    send_until("velocities", [0.4, 0.5, 0.6], lambda: list(sim.target_velocity.values()) == [0.4, 0.5, 0.6])
    send_until("velocities", [0.7, 0.8], lambda: list(sim.target_velocity.values()) == [0.0, 0.0, 0.0])

    send_until("forces", [4.0, 5.0, 6.0], lambda: list(sim.target_force.values()) == [4.0, 5.0, 6.0])
    send_until("forces", [7.0], lambda: list(sim.target_force.values()) == [0.0, 0.0, 0.0])

    send_until("positions", [0.4, 0.5, 0.6], lambda: list(sim.target_position.values()) == [0.4, 0.5, 0.6])
    server = manager.node.robot_managers[0].rds
    send_until("positions", [0.7, 0.8], lambda: len(server.get_target_joint_positions()) == 2)
    manager.sys_call_actuation()
    assert list(sim.target_position.values()) == [0.4, 0.5, 0.6]


def test_two_robots_with_the_same_name(manager, sim):
    # Then their aliases have an index, and a topic can't have brackets in its name
    assert add_robot(manager, sim, "/Robot[0]").is_enabled()
    assert add_robot(manager, sim, "/Robot[1]").is_enabled()


def test_older_simulator(manager, monkeypatch, sim):
    # CoppeliaSim 4.7 has another name for the type of the joints
    monkeypatch.delattr(FakeSim, "sceneobject_joint")
    monkeypatch.setattr(FakeSim, "object_joint_type", 1, raising=False)
    assert add_robot(manager, sim, "/OldRobot").is_enabled()


@pytest.mark.parametrize("arguments", [
    {},
    {"robot_base_handle": ROBOT, "joint_names": ["a"]},
    {"joint_names": ["a"]},
], ids=["neither", "both", "names_are_not_implemented"])
def test_robot_needs_a_base(manager, sim, arguments):
    with pytest.raises(Exception, match="specify|implemented"):
        SimROS2RobotManager(topic_prefix="/Robot", rclcpp_node=manager.rclcpp_node, sim=sim, **arguments)


class ObjectClient(Node):
    """Receives the pose of an object of the simulation, and sends it another one."""

    def __init__(self, name, topic):
        super().__init__(name)
        self.received = None
        self.own_executor = SingleThreadedExecutor()  # The manager uses the global one
        self.own_executor.add_node(self)
        self.create_subscription(PoseStamped, f"{topic}/get/pose", self._callback, 1)
        self.publisher = self.create_publisher(PoseStamped, f"{topic}/set/pose", 1)

    def _callback(self, msg):
        p, q = msg.pose.position, msg.pose.orientation
        self.received = [p.x, p.y, p.z, q.x, q.y, q.z, q.w]

    def send(self, pose):
        msg = PoseStamped()
        p, q = msg.pose.position, msg.pose.orientation
        p.x, p.y, p.z, q.x, q.y, q.z, q.w = pose
        self.publisher.publish(msg)

    def spin(self):
        self.own_executor.spin_once(timeout_sec=0.01)
        return self


def test_object(manager, sim):
    manager.node.add_object_manager(SimROS2ObjectManager(object_handle=OBJECT, node=manager.node, sim=sim))
    client = ObjectClient("test_simros2_object_client", "/sas_robot_driver_coppeliasim/object/Frame_1_/x")
    step_until(manager, lambda: client.spin().received is not None)
    assert client.received == pytest.approx([1.0, 2.0, 3.0, 0.0, 0.0, math.sqrt(0.5), math.sqrt(0.5)])

    # Half a turn around x
    pose = [4.0, 5.0, 6.0, 1.0, 0.0, 0.0, 0.0]
    step_until(manager, lambda: client.send(pose) or sim.poses[OBJECT] == pytest.approx(pose))

    # Afterwards the simulation can move the object
    for _ in range(10):
        manager.sys_call_actuation()
        manager.sys_call_sensing()
    sim.poses[OBJECT] = [7.0, 8.0, 9.0, 0.0, 0.0, 0.0, 1.0]
    manager.sys_call_actuation()
    assert sim.poses[OBJECT] == [7.0, 8.0, 9.0, 0.0, 0.0, 0.0, 1.0]


@pytest.mark.parametrize("handles", [[OBJECT], [OBJECT, OTHER_OBJECT]], ids=["one", "two"])
def test_objects_move_in_every_step(manager, sim, handles):
    topics = {OBJECT: "/sas_robot_driver_coppeliasim/object/Frame_1_/x",
              OTHER_OBJECT: "/sas_robot_driver_coppeliasim/object/Frame/xd"}
    clients = {handle: ObjectClient(f"test_simros2_{len(handles)}_objects_client_{handle}", topics[handle])
               for handle in handles}
    for handle in handles:
        manager.node.add_object_manager(SimROS2ObjectManager(object_handle=handle, node=manager.node, sim=sim))
    step_until(manager, lambda: all([client.spin().received for client in clients.values()]))

    for step in range(1, 6):
        for client in clients.values():
            client.send([float(step), 0.0, 0.0, 0.0, 0.0, 0.0, 1.0])
        time.sleep(0.2)
        manager.sys_call_sensing()
        manager.sys_call_actuation()
        assert [sim.poses[handle][0] for handle in handles] == [step] * len(handles), f"In step {step}"
