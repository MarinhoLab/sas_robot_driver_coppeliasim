#pragma once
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
#   Based on `sas` ros composer.
#
# ################################################################*/

/**
 * @file sas_robot_driver_coppeliasim.hpp
 * @brief RobotDriver for CoppeliaSim via ZMQ.
 */

#include <atomic>
#include <memory>
#include <string>
#include <tuple>
#include <vector>

#include <sas_core/sas_robot_driver.hpp>

#include <dqrobotics/interfaces/coppeliasim/DQ_CoppeliaSimInterfaceZMQ.h>

namespace sas
{

/**
 * @brief Configuration for RobotDriverCoppeliaSim.
 */
struct RobotDriverCoppeliaSimConfiguration
{
    int port{};                                  ///< ZMQ port number.
    std::string ip;                              ///< CoppeliaSim IP address.
    int timeout = 1000;                          ///< Connection timeout in milliseconds.
    std::vector<std::string> robot_joint_names;  ///< Names of the joints to control.
    /// Minimum and maximum joint positions in radians. If both are empty, one turn in each direction for every joint.
    std::tuple<Eigen::VectorXd, Eigen::VectorXd> joint_limits;
};

/**
 * @brief RobotDriver for CoppeliaSim via ZMQ.
 */
class RobotDriverCoppeliaSim : public RobotDriver
{
private:
    RobotDriverCoppeliaSimConfiguration configuration_;  ///< Driver configuration.
    Eigen::VectorXd joint_positions_;                    ///< Cached joint positions.
    std::shared_ptr<DQ_CoppeliaSimInterfaceZMQ> csi_;    ///< CoppeliaSim ZMQ interface.

public:
    // Prevent copies as usually drivers have threads
    RobotDriverCoppeliaSim(const RobotDriverCoppeliaSim&) = delete;
    RobotDriverCoppeliaSim() = delete;
    ~RobotDriverCoppeliaSim() override;

    /**
     * @brief Constructs the driver.
     * @param configuration Driver configuration parameters.
     * @param shutdown_signaler Shared shutdown signaler, typically shared with the ROS wrapper.
     * @throws std::runtime_error if the joint limits do not have one value for each joint, or if a minimum is larger
     * than its maximum.
     */
    RobotDriverCoppeliaSim(const RobotDriverCoppeliaSimConfiguration& configuration,
                           const std::shared_ptr<marinholab::sas::core::ShutdownSignaler>& shutdown_signaler);

    /**
     * @brief Returns current joint positions in radians.
     * @return Joint positions as a Eigen::VectorXd.
     */
    Eigen::VectorXd get_joint_positions() override;

    /**
     * @brief Sets joint positions and target joint positions.
     * @param desired_joint_positions_rad Desired joint positions in radians.
     */
    void set_target_joint_positions(const Eigen::VectorXd& desired_joint_positions_rad) override;

    /**
     * @brief Returns the joint position limits, by default those of the configuration. The limits in the simulator
     * are not read.
     * @return Tuple of (min, max) joint position vectors in radians.
     */
    std::tuple<Eigen::VectorXd, Eigen::VectorXd> get_joint_limits() override;

    /**
     * @brief Connects to the CoppeliaSim instance.
     */
    void connect() override;

    /**
     * @brief Disconnects from the CoppeliaSim instance.
     */
    void disconnect() override;

    /**
     * @brief Initializes the driver state.
     */
    void initialize() override;

    /**
     * @brief Deinitializes the driver state.
     */
    void deinitialize() override;
};
}  // namespace sas
