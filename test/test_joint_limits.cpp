/*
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
#
# ################################################################*/

/**
 * @file test_joint_limits.cpp
 * @brief Tests of the joint limits of RobotDriverCoppeliaSim. They need no simulator.
 */

#include <stdexcept>
#include <tuple>

#include <dqrobotics/utils/DQ_Constants.h>
#include <gtest/gtest.h>

#include <sas_robot_driver_coppeliasim/sas_robot_driver_coppeliasim.hpp>

namespace
{
using Limits = std::tuple<Eigen::VectorXd, Eigen::VectorXd>;

sas::RobotDriverCoppeliaSim create_driver(const Limits& joint_limits)
{
    sas::RobotDriverCoppeliaSimConfiguration configuration;
    configuration.robot_joint_names = {"joint_1", "joint_2", "joint_3"};
    configuration.joint_limits = joint_limits;
    return {configuration, std::make_shared<marinholab::sas::core::ShutdownSignaler>()};
}
}  // namespace

TEST(JointLimits, AreThoseOfTheConfiguration)
{
    const Limits limits{Eigen::Vector3d(-1, -2, 0.5), Eigen::Vector3d(1, 3, 0.5)};
    EXPECT_EQ(create_driver(limits).get_joint_limits(), limits);
}

TEST(JointLimits, AreOneTurnByDefault)
{
    const auto [min, max] = create_driver({}).get_joint_limits();
    EXPECT_EQ(min, Eigen::VectorXd::Constant(3, -2 * DQ_robotics::pi));
    EXPECT_EQ(max, Eigen::VectorXd::Constant(3, 2 * DQ_robotics::pi));
}

TEST(JointLimits, CanBeChanged)
{
    auto driver = create_driver({});
    const Limits limits{Eigen::Vector3d(-1, -2, -3), Eigen::Vector3d(1, 2, 3)};
    driver.set_joint_limits(limits);
    EXPECT_EQ(driver.get_joint_limits(), limits);
}

TEST(JointLimits, HaveToFitTheRobot)
{
    const Eigen::VectorXd two = Eigen::VectorXd::Ones(2);
    const Eigen::VectorXd three = Eigen::VectorXd::Ones(3);
    const Eigen::VectorXd none;
    EXPECT_THROW(create_driver({-two, two}), std::runtime_error);
    EXPECT_THROW(create_driver({-three, two}), std::runtime_error);
    EXPECT_THROW(create_driver({-three, none}), std::runtime_error);
    EXPECT_THROW(create_driver({three, -three}), std::runtime_error);
}
