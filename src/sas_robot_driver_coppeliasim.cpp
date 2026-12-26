/*
# Copyright (c) 2016-2025 Murilo Marques Marinho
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
# ################################################################
#
#   Author: Murilo M. Marinho, email: murilomarinho@ieee.org
#   Based on sas_robot_driver_ur.cpp
#
# ################################################################*/

/**
 * @file sas_robot_driver_coppeliasim.cpp
 * @brief RobotDriverCoppeliaSim implementation.
 */

#include "sas_robot_driver_coppeliasim/sas_robot_driver_coppeliasim.hpp"
#include <dqrobotics/utils/DQ_Constants.h>
#include <sas_core/eigen3_std_conversions.hpp>

namespace sas
{

// The signature stays as it is, so that programs built with earlier versions still find it.
RobotDriverCoppeliaSim::RobotDriverCoppeliaSim(
    // NOLINTNEXTLINE(modernize-pass-by-value)
    const RobotDriverCoppeliaSimConfiguration& configuration,
    const std::shared_ptr<marinholab::sas::core::ShutdownSignaler>& shutdown_signaler)
    : RobotDriver(shutdown_signaler), configuration_(configuration)
{
    const auto dof = static_cast<Eigen::Index>(configuration_.robot_joint_names.size());
    joint_limits_ = configuration_.joint_limits;
    auto& [joint_positions_min, joint_positions_max] = joint_limits_;
    if (joint_positions_min.size() == 0 && joint_positions_max.size() == 0)
    {
        joint_positions_max = Eigen::VectorXd::Constant(dof, 2 * pi);
        joint_positions_min = -joint_positions_max;
    }
    if (joint_positions_min.size() != dof || joint_positions_max.size() != dof)
        throw std::runtime_error("::The robot has " + std::to_string(dof) + " joints, but there are " +
                                 std::to_string(joint_positions_min.size()) + " minimum and " +
                                 std::to_string(joint_positions_max.size()) + " maximum joint limits.");
    if ((joint_positions_min.array() > joint_positions_max.array()).any())
        throw std::runtime_error("::A minimum joint limit is larger than its maximum.");

    csi_ = std::make_shared<DQ_CoppeliaSimInterfaceZMQ>();
}

RobotDriverCoppeliaSim::~RobotDriverCoppeliaSim() = default;

/**
 * @brief Returns current joint positions in radians.
 *
 * Throws if the interface is in an invalid state (e.g., not connected).
 *
 * @return Joint positions as a Eigen::VectorXd.
 */
Eigen::VectorXd RobotDriverCoppeliaSim::get_joint_positions()
{
    return csi_->get_joint_positions(configuration_.robot_joint_names);
}

/**
 * @brief Sets joint positions and target joint positions.
 * @param desired_joint_positions_rad Desired joint positions in radians.
 */
void RobotDriverCoppeliaSim::set_target_joint_positions(const Eigen::VectorXd& desired_joint_positions_rad)
{
    csi_->set_joint_positions(configuration_.robot_joint_names, desired_joint_positions_rad);
    csi_->set_joint_target_positions(configuration_.robot_joint_names, desired_joint_positions_rad);
}

/**
 * @brief Connects to the CoppeliaSim instance.
 *
 * Throws std::runtime_error if the connection attempt fails.
 */
void RobotDriverCoppeliaSim::connect()
{
    if (!csi_->connect(configuration_.ip, configuration_.port, configuration_.timeout))
    {
        throw std::runtime_error("::Unable to connect to CoppeliaSim.");
    }
}

/**
 * @brief Initializes the driver state.
 *
 * Reads the initial joint positions to ensure the internal state is valid
 * before the control loop begins.
 */
void RobotDriverCoppeliaSim::initialize()
{
    csi_->get_joint_positions(configuration_.robot_joint_names);
}

/**
 * @brief Deinitializes the driver state.
 */
void RobotDriverCoppeliaSim::deinitialize()
{
    //Nothing to do.
}

/**
 * @brief Disconnects from the CoppeliaSim instance.
 */
void RobotDriverCoppeliaSim::disconnect()
{
    //Nothing to do
}

/**
 * @brief Returns the joint position limits, by default those of the configuration. The limits in the simulator
 * are not read.
 *
 * @return Tuple of (min, max) joint position vectors in radians.
 */
std::tuple<Eigen::VectorXd, Eigen::VectorXd> RobotDriverCoppeliaSim::get_joint_limits()
{
    return joint_limits_;
}

}  // namespace sas
