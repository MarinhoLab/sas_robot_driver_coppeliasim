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
#   Based on sas_robot_driver_ur
#
# ################################################################*/

/**
 * @file sas_robot_driver_coppeliasim_node.cpp
 * @brief ROS 2 node entry point for RobotDriverCoppeliaSim.
 */
#include <rclcpp/rclcpp.hpp>
#include <sas_common/sas_common.hpp>
#include <sas_core/eigen3_std_conversions.hpp>
#include <sas_robot_driver/sas_robot_driver_ros.hpp>
#include <sas_robot_driver_coppeliasim/sas_robot_driver_coppeliasim.hpp>
#include <dqrobotics/utils/DQ_Math.h>

/*********************************************
 * SIGNAL HANDLER
 * *******************************************/
#include <csignal>
// The signal handler can only reach a global variable.
// NOLINTNEXTLINE(cppcoreguidelines-avoid-non-const-global-variables)
static std::atomic_bool kill_this_process(false);
/** @brief Sets the kill flag on SIGINT. */
void sig_int_handler(int)
{
    kill_this_process = true;
}

/**
 * @brief Node entry point.
 *
 * Loads ROS 2 parameters, instantiates RobotDriverCoppeliaSim and
 * RobotDriverROS, then runs the control loop until interrupted.
 */
int main(int argc, char** argv)
{
    if (signal(SIGINT, sig_int_handler) == SIG_ERR)
    {
        throw std::runtime_error("::Error setting the signal int handler.");
    }

    rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);

    auto node = std::make_shared<rclcpp::Node>("sas_robot_driver_myrobot");

    try
    {
        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Loading parameters from parameter server.");

        sas::RobotDriverCoppeliaSimConfiguration configuration;

        std::vector<double> joint_limits_min;
        std::vector<double> joint_limits_max;
        sas::get_ros_parameter(node, "joint_limits_min", joint_limits_min);
        sas::get_ros_parameter(node, "joint_limits_max", joint_limits_max);
        configuration.joint_limits = {DQ_robotics::deg2rad(sas::std_vector_double_to_vectorxd(joint_limits_min)),
                                      DQ_robotics::deg2rad(sas::std_vector_double_to_vectorxd(joint_limits_max))};

        sas::get_ros_parameter(node, "robot_joint_names", configuration.robot_joint_names);
        sas::get_ros_optional_parameter(node, "ip", configuration.ip, std::string("127.0.0.1"));
        sas::get_ros_optional_parameter(node, "port", configuration.port, 23000);
        sas::get_ros_optional_parameter(node, "timeout", configuration.timeout, 1000);
        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Parameters OK.");

        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Instantiating RobotDriverMyRobot.");
        auto shutdown_signaler = std::make_shared<marinholab::sas::core::ShutdownSignaler>(&kill_this_process);
        auto robot_driver_coppeliasim = std::make_shared<sas::RobotDriverCoppeliaSim>(configuration, shutdown_signaler);

        sas::RobotDriverROSConfiguration robot_driver_ros_configuration;
        sas::get_ros_parameter(node, "thread_sampling_time_sec",
                               robot_driver_ros_configuration.thread_sampling_time_sec);
        robot_driver_ros_configuration.robot_driver_provider_prefix = node->get_name();

        RCLCPP_INFO_STREAM_ONCE(node->get_logger(), "::Instantiating RobotDriverROS.");
        sas::RobotDriverROS robot_driver_ros(node, robot_driver_coppeliasim, robot_driver_ros_configuration,
                                             shutdown_signaler);
        robot_driver_ros.control_loop();
    }
    catch (const std::exception& e)
    {
        RCLCPP_ERROR_STREAM_ONCE(node->get_logger(), std::string("::Exception::") + e.what());
    }

    return 0;
}
