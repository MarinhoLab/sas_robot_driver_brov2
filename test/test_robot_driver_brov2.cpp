/*
# Copyright (c) 2026 Murilo Marques Marinho
#
#    This file is part of sas_robot_driver_brov2.
#
#    sas_robot_driver_brov2 is free software: you can redistribute it and/or modify
#    it under the terms of the GNU Lesser General Public License as published by
#    the Free Software Foundation, either version 2.1 of the License, or
#    (at your option) any later version.
#
#    sas_robot_driver_brov2 is distributed in the hope that it will be useful,
#    but WITHOUT ANY WARRANTY; without even the implied warranty of
#    MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
#    GNU Lesser General Public License for more details.
#
#    You should have received a copy of the GNU Lesser General Public License
#    along with sas_robot_driver_brov2.  If not, see <https://www.gnu.org/licenses/>.
*/

/**
 * @file test_robot_driver_brov2.cpp
 * @brief Tests of the driver class with a stand-in for MAVROS.
 *
 * test_brov2_node.py tests the node.
 */

#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdlib>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include <gtest/gtest.h>
#include <mavros_msgs/msg/override_rc_in.hpp>
#include <mavros_msgs/msg/state.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sas_robot_driver_brov2/sas_robot_driver_brov2.hpp>

using mavros_msgs::msg::OverrideRCIn;
using mavros_msgs::msg::State;
using rcl_interfaces::srv::SetParameters;

namespace
{

/// MAVROS with an armed vehicle that accepts all parameters.
class Mavros
{
private:
    std::mutex mutex_;
    std::vector<OverrideRCIn> overrides_;
    std::shared_ptr<rclcpp::Node> node_{std::make_shared<rclcpp::Node>("mavros")};
    rclcpp::Service<SetParameters>::SharedPtr service_;
    rclcpp::Subscription<OverrideRCIn>::SharedPtr subscription_;
    rclcpp::Publisher<State>::SharedPtr publisher_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::executors::SingleThreadedExecutor executor_;
    std::thread thread_;

public:
    explicit Mavros(const std::string& name = "/mavros")
    {
        service_ = node_->create_service<SetParameters>(
            name + "/param/set_parameters",
            [](const SetParameters::Request::SharedPtr& request, const SetParameters::Response::SharedPtr& response)
            {
                response->results.resize(request->parameters.size());
                for (auto& result : response->results)
                    result.successful = true;
            });
        subscription_ = node_->create_subscription<OverrideRCIn>(name + "/rc/override", rclcpp::QoS(1000),
                                                                 [this](const OverrideRCIn& message)
                                                                 {
                                                                     const std::scoped_lock lock(mutex_);
                                                                     overrides_.push_back(message);
                                                                 });
        publisher_ = node_->create_publisher<State>(name + "/state", rclcpp::QoS(10).transient_local());
        timer_ = node_->create_wall_timer(std::chrono::milliseconds(20),
                                          [this]()
                                          {
                                              State state;
                                              state.connected = true;
                                              state.armed = true;
                                              publisher_->publish(state);
                                          });
        executor_.add_node(node_);
        thread_ = std::thread([this]() { executor_.spin(); });
    }

    ~Mavros()
    {
        // A cancel() before the start of spin() has no effect, and then the thread never ends
        while (!executor_.is_spinning())
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        executor_.cancel();
        thread_.join();
    }

    /// The channels of all messages until now.
    std::vector<OverrideRCIn> get_overrides()
    {
        const std::scoped_lock lock(mutex_);
        return overrides_;
    }

    /// Wait until so many messages have arrived, and provide them.
    std::vector<OverrideRCIn> wait_for_overrides(const size_t number)
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        while (get_overrides().size() < number && std::chrono::steady_clock::now() < deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        return get_overrides();
    }
};

class RobotDriverBrov2Test : public testing::Test
{
protected:
    std::atomic_bool break_loops_{false};
    std::unique_ptr<Mavros> mavros_;
    std::unique_ptr<sas::RobotDriverBrov2> driver_;

    /// Six thrusters, and each one makes the force or the moment of one axis.
    static sas::RobotDriverBrov2Configuration get_configuration()
    {
        sas::RobotDriverBrov2Configuration configuration;
        for (int i = 1; i <= 6; i++)
            configuration.thruster_configs.push_back(
                {i, 1500, 1, -30.0, 30.0, 1100.0, 1900.0, 30.0, "SERVO" + std::to_string(i) + "_FUNCTION"});
        configuration.pwm_mapping = "linear";
        configuration.rc_override_topic = "/mavros/rc/override";
        configuration.v_bus = 16.0;
        configuration.B = Eigen::MatrixXd::Identity(6, 6);
        return configuration;
    }

    static void SetUpTestSuite()
    {
        // These are the topics of a real vehicle, so nothing of this may reach other computers or programs.
        setenv("ROS_DOMAIN_ID", std::to_string(1 + getpid() % 101).c_str(), 1);
        setenv("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST", 1);
        rclcpp::init(0, nullptr);
    }

    static void TearDownTestSuite() { rclcpp::shutdown(); }

    void SetUp() override
    {
        mavros_ = std::make_unique<Mavros>();
        driver_ = std::make_unique<sas::RobotDriverBrov2>(
            get_configuration(), std::make_shared<marinholab::sas::core::ShutdownSignaler>(&break_loops_));
    }

    void TearDown() override
    {
        driver_->deinitialize();
        driver_->disconnect();
    }

    static bool all_thrusters_are(const OverrideRCIn& message, const int pwm)
    {
        return std::all_of(message.channels.begin(), message.channels.begin() + 6,
                           [pwm](const int channel) { return channel == pwm; });
    }
};

TEST_F(RobotDriverBrov2Test, Order)
{
    const Eigen::VectorXd wrench = Eigen::VectorXd::Constant(6, 10.0);
    EXPECT_THROW(driver_->initialize(), std::runtime_error);
    EXPECT_THROW(driver_->get_joint_positions(), std::runtime_error);
    EXPECT_THROW(driver_->get_joint_torques(), std::runtime_error);
    EXPECT_THROW(driver_->set_target_joint_torques(wrench), std::runtime_error);

    driver_->connect();
    EXPECT_THROW(driver_->connect(), std::runtime_error);
    EXPECT_THROW(driver_->get_joint_torques(), std::runtime_error);
    EXPECT_THROW(driver_->set_target_joint_torques(wrench), std::runtime_error);
    EXPECT_TRUE(mavros_->get_overrides().empty());

    driver_->initialize();
    EXPECT_EQ(driver_->get_joint_positions(), Eigen::VectorXd::Constant(6, 1500.0));
    EXPECT_EQ(driver_->get_joint_torques(), Eigen::VectorXd::Zero(6));

    driver_->set_target_joint_torques(wrench);
    EXPECT_EQ(driver_->get_joint_positions(), Eigen::VectorXd::Constant(6, 1580.0));
    EXPECT_EQ(driver_->get_joint_torques(), wrench);

    const auto overrides = mavros_->wait_for_overrides(2);
    ASSERT_EQ(overrides.size(), 2);
    EXPECT_TRUE(all_thrusters_are(overrides[0], 1500));
    EXPECT_TRUE(all_thrusters_are(overrides[1], 1580));
    // The other channels belong to somebody else.
    for (const auto& message : overrides)
        EXPECT_TRUE(std::all_of(message.channels.begin() + 6, message.channels.end(),
                                [](const int channel) { return channel == OverrideRCIn::CHAN_NOCHANGE; }));
}

TEST_F(RobotDriverBrov2Test, MavrosWithAnotherName)
{
    mavros_.reset();  // There is nothing at the default names any more
    mavros_ = std::make_unique<Mavros>("/vehicle_2/mavros");
    auto configuration = get_configuration();
    configuration.rc_override_topic = "/vehicle_2/mavros/rc/override";
    configuration.param_service_name = "/vehicle_2/mavros/param/set_parameters";
    configuration.state_topic = "/vehicle_2/mavros/state";
    driver_ = std::make_unique<sas::RobotDriverBrov2>(
        configuration, std::make_shared<marinholab::sas::core::ShutdownSignaler>(&break_loops_));

    driver_->connect();
    driver_->initialize();
    driver_->set_target_joint_torques(Eigen::VectorXd::Constant(6, 10.0));
    const auto overrides = mavros_->wait_for_overrides(2);
    ASSERT_EQ(overrides.size(), 2);
    EXPECT_TRUE(all_thrusters_are(overrides[1], 1580));
}

TEST_F(RobotDriverBrov2Test, WrongTargets)
{
    driver_->connect();
    driver_->initialize();
    EXPECT_THROW(driver_->set_target_joint_positions(Eigen::VectorXd::Zero(6)), std::runtime_error);
    EXPECT_THROW(driver_->set_target_joint_torques(Eigen::VectorXd::Zero(5)), std::runtime_error);
    for (const double value : {std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::infinity()})
    {
        Eigen::VectorXd wrench = Eigen::VectorXd::Zero(6);
        wrench(2) = value;
        EXPECT_THROW(driver_->set_target_joint_torques(wrench), std::runtime_error);
    }
    EXPECT_EQ(driver_->get_joint_torques(), Eigen::VectorXd::Zero(6));
    driver_->deinitialize();

    // Neutral at the beginning and at the end, and nothing in between
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    const auto overrides = mavros_->wait_for_overrides(2);
    EXPECT_EQ(overrides.size(), 2);
    for (const auto& message : overrides)
        EXPECT_TRUE(all_thrusters_are(message, 1500));
}

TEST_F(RobotDriverBrov2Test, NeutralIsTheLastCommand)
{
    constexpr int REPETITIONS = 300;
    driver_->connect();
    int not_neutral = 0;
    size_t number = 0;
    for (int i = 0; i < REPETITIONS; i++)
    {
        driver_->initialize();
        driver_->set_target_joint_torques(Eigen::VectorXd::Constant(6, 10.0));
        driver_->deinitialize();
        number += 3;
        const auto overrides = mavros_->wait_for_overrides(number);
        ASSERT_EQ(overrides.size(), number);
        if (!all_thrusters_are(overrides.back(), 1500))
            not_neutral++;
    }
    EXPECT_EQ(not_neutral, 0) << "of " << REPETITIONS << " times";
}

}  // namespace
