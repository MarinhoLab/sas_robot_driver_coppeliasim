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
"""Test that the node uses its joint limits. It needs no simulator, because the node stops before it looks for one."""

import subprocess

import pytest
from ament_index_python.packages import get_package_prefix

PACKAGE = "sas_robot_driver_coppeliasim"


@pytest.mark.parametrize("limits_min, limits_max, error", [
    ("[-90.0]", "[90.0, 90.0]", "The robot has 2 joints, but there are 1 minimum and 2 maximum joint limits"),
    ("[-90.0, 45.0]", "[90.0, 30.0]", "A minimum joint limit is larger than its maximum"),
])
def test_wrong_joint_limits(limits_min, limits_max, error):
    command = [f"{get_package_prefix(PACKAGE)}/lib/{PACKAGE}/sas_robot_driver_coppeliasim_node", "--ros-args"]
    for parameter, value in {
        "ip": "127.0.0.1", "port": 23000, "timeout": 1000, "robot_joint_names": "[joint_1, joint_2]",
        "joint_limits_min": limits_min, "joint_limits_max": limits_max, "thread_sampling_time_sec": 0.002,
    }.items():
        command += ["-p", f"{parameter}:={value}"]
    node = subprocess.run(command, capture_output=True, text=True, timeout=30, check=False)
    assert error in node.stdout + node.stderr
