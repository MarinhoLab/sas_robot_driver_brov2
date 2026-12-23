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
 * @file test_driver_thruster_mapping.cpp
 * @brief Tests of the mapping from the force of a thruster to its PWM.
 */

#include <cmath>
#include <stdexcept>
#include <vector>

#include <gtest/gtest.h>
#include <sas_robot_driver_brov2/driver_thruster_mapping.hpp>

namespace
{

/// The coefficients of a curve with the same PWM for all forces and voltages.
std::vector<double> constant(const double pwm)
{
    std::vector<double> coefficients(14, 0.0);
    coefficients[0] = pwm;
    return coefficients;
}

TEST(ThrusterMapping, Linear)
{
    EXPECT_DOUBLE_EQ(sas::force_to_pwm_linear(0.0, 1100.0, 1900.0), 1500.0);
    EXPECT_DOUBLE_EQ(sas::force_to_pwm_linear(10.0, 1100.0, 1900.0), 1580.0);
    EXPECT_DOUBLE_EQ(sas::force_to_pwm_linear(-10.0, 1100.0, 1900.0), 1420.0);
    EXPECT_DOUBLE_EQ(sas::force_to_pwm_linear(1000.0, 1100.0, 1900.0), 1900.0);
    EXPECT_DOUBLE_EQ(sas::force_to_pwm_linear(-1000.0, 1100.0, 1900.0), 1100.0);
}

TEST(ThrusterMapping, TermsOfTheThrustCurve)
{
    // The powers of the force and of the voltage that belong to each coefficient of the configuration
    const std::vector<std::pair<int, int>> powers{{0, 0}, {1, 0}, {0, 1}, {2, 0}, {1, 1}, {0, 2}, {3, 0},
                                                  {2, 1}, {1, 2}, {0, 3}, {4, 0}, {3, 1}, {2, 2}, {1, 3}};
    const double force = -3.0;
    const double voltage = 14.0;
    for (size_t i = 0; i < powers.size(); i++)
    {
        std::vector<double> coefficients(powers.size(), 0.0);
        coefficients[i] = 2.0;
        EXPECT_DOUBLE_EQ(sas::bivariate_poly(force, voltage, coefficients),
                         2.0 * std::pow(force, powers[i].first) * std::pow(voltage, powers[i].second))
            << "coefficient " << i;
    }
    EXPECT_THROW(sas::bivariate_poly(force, voltage, std::vector<double>(13, 0.0)), std::invalid_argument);
    EXPECT_THROW(sas::bivariate_poly(force, voltage, std::vector<double>(15, 0.0)), std::invalid_argument);
}

TEST(ThrusterMapping, ThrustCurveOfEachDirection)
{
    const auto pwm = [](const double force, const double forward, const double reverse)
    {
        return sas::force_to_pwm_bivariate(force, 16.0, constant(forward), constant(reverse), 1500, 30, 1100.0, 1900.0);
    };

    EXPECT_DOUBLE_EQ(pwm(5.0, 1600.0, 1400.0), 1600.0);
    EXPECT_DOUBLE_EQ(pwm(-5.0, 1600.0, 1400.0), 1400.0);
    // The limits
    EXPECT_DOUBLE_EQ(pwm(5.0, 2500.0, 1400.0), 1900.0);
    EXPECT_DOUBLE_EQ(pwm(-5.0, 1600.0, 500.0), 1100.0);
    // A force that is too small for the thruster
    EXPECT_DOUBLE_EQ(pwm(0.0, 1600.0, 1400.0), 1500.0);
    EXPECT_DOUBLE_EQ(pwm(0.39, 1600.0, 1400.0), 1500.0);
    EXPECT_DOUBLE_EQ(pwm(0.41, 1600.0, 1400.0), 1600.0);
    EXPECT_DOUBLE_EQ(pwm(-0.30, 1600.0, 1400.0), 1500.0);
    EXPECT_DOUBLE_EQ(pwm(-0.32, 1600.0, 1400.0), 1400.0);
    // A PWM that does not turn the thruster
    EXPECT_DOUBLE_EQ(pwm(5.0, 1530.0, 1400.0), 1500.0);
    EXPECT_DOUBLE_EQ(pwm(5.0, 1531.0, 1400.0), 1531.0);
    EXPECT_DOUBLE_EQ(pwm(-5.0, 1600.0, 1470.0), 1500.0);
    EXPECT_DOUBLE_EQ(pwm(-5.0, 1600.0, 1469.0), 1469.0);
}

TEST(ThrusterMapping, VoltageRangeOfTheThrustCurves)
{
    std::vector<double> curve(14, 0.0);
    curve[2] = 100.0;  // The PWM is 100 times the voltage
    const auto pwm = [&](const double force, const double voltage)
    { return sas::force_to_pwm_bivariate(force, voltage, curve, curve, 1500, 30, 1100.0, 1900.0); };

    for (const double force : {-5.0, 5.0})
    {
        EXPECT_DOUBLE_EQ(pwm(force, 14.0), 1400.0);
        EXPECT_DOUBLE_EQ(pwm(force, 3.0), 1200.0);
        EXPECT_DOUBLE_EQ(pwm(force, 11.9), 1200.0);
        EXPECT_DOUBLE_EQ(pwm(force, 18.1), 1800.0);
        EXPECT_DOUBLE_EQ(pwm(force, 50.0), 1800.0);
    }
}

}  // namespace
