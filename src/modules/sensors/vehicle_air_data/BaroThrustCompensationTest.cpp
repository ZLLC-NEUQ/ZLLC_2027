/****************************************************************************
 *
 *   Copyright (c) 2026 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

#include "BaroThrustCompensation.hpp"

#include <cmath>
#include <cstdint>
#include <limits>

#include <gtest/gtest.h>

using sensors::BaroThrustCompensation;

TEST(BaroThrustCompensationTest, averagesClampedMotorCommandSquares)
{
	const float commands[] {0.5f, -0.2f, 1.25f, 0.f, NAN};
	EXPECT_FLOAT_EQ(BaroThrustCompensation::motorSignal(commands, 4), 0.3125f);
	EXPECT_TRUE(std::isnan(BaroThrustCompensation::motorSignal(commands, 5)));
	EXPECT_TRUE(std::isnan(BaroThrustCompensation::motorSignal(commands, 0)));
	const float too_many_motors[13] {};
	EXPECT_TRUE(std::isnan(BaroThrustCompensation::motorSignal(too_many_motors, 13)));
	const float infinite_command[] {std::numeric_limits<float>::infinity()};
	EXPECT_TRUE(std::isnan(BaroThrustCompensation::motorSignal(infinite_command, 1)));
}

TEST(BaroThrustCompensationTest, clipsSignedPressureBias)
{
	BaroThrustCompensation compensation;
	BaroThrustCompensation::Sample sample{};

	compensation.update(10000, 0.5f, 120.f, 40.f, 0);
	ASSERT_TRUE(compensation.estimateAt(10000, sample));
	EXPECT_FLOAT_EQ(sample.pressure_bias_pa, 40.f);

	compensation.reset();
	compensation.update(20000, 0.5f, -120.f, 40.f, 0);
	ASSERT_TRUE(compensation.estimateAt(20000, sample));
	EXPECT_FLOAT_EQ(sample.pressure_bias_pa, -40.f);
}

TEST(BaroThrustCompensationTest, retrievesMostRecentSampleAtOrBeforeQuery)
{
	BaroThrustCompensation compensation;
	BaroThrustCompensation::Sample sample{};

	compensation.update(10000, 0.25f, 80.f, 100.f, 0);
	compensation.update(30000, 0.75f, 80.f, 100.f, 0);

	EXPECT_FALSE(compensation.estimateAt(9999, sample));
	ASSERT_TRUE(compensation.estimateAt(29999, sample));
	EXPECT_EQ(sample.timestamp, 10000u);
	EXPECT_FLOAT_EQ(sample.motor_signal, 0.25f);
	EXPECT_FLOAT_EQ(sample.pressure_bias_pa, 20.f);

	ASSERT_TRUE(compensation.estimateAt(30000, sample));
	EXPECT_EQ(sample.timestamp, 30000u);
	EXPECT_FLOAT_EQ(sample.motor_signal, 0.75f);
	EXPECT_FLOAT_EQ(sample.pressure_bias_pa, 60.f);
	EXPECT_TRUE(compensation.estimateAt(130000, sample));
	EXPECT_FALSE(compensation.estimateAt(130001, sample));
}

TEST(BaroThrustCompensationTest, filtersBiasAndRestartsAfterGap)
{
	BaroThrustCompensation compensation;
	BaroThrustCompensation::Sample sample{};
	constexpr uint64_t time_constant_us = 20000;

	compensation.update(10000, 0.25f, 80.f, 100.f, time_constant_us);
	ASSERT_TRUE(compensation.estimateAt(10000, sample));
	EXPECT_FLOAT_EQ(sample.pressure_bias_pa, 20.f);

	compensation.update(30000, 0.75f, 80.f, 100.f, time_constant_us);
	ASSERT_TRUE(compensation.estimateAt(30000, sample));
	EXPECT_FLOAT_EQ(sample.pressure_bias_pa, 40.f);

	compensation.update(130001, 0.125f, 80.f, 100.f, time_constant_us);
	EXPECT_FALSE(compensation.estimateAt(30000, sample));
	ASSERT_TRUE(compensation.estimateAt(130001, sample));
	EXPECT_FLOAT_EQ(sample.pressure_bias_pa, 10.f);
}

TEST(BaroThrustCompensationTest, invalidInputCannotProduceAnEstimate)
{
	BaroThrustCompensation compensation;
	BaroThrustCompensation::Sample sample{};

	compensation.update(0, 0.5f, 80.f, 100.f, 0);
	EXPECT_FALSE(compensation.estimateAt(0, sample));

	compensation.update(10000, 0.5f, 80.f, 100.f, 0);
	compensation.update(9999, 1.f, 80.f, 100.f, 0);
	EXPECT_FALSE(compensation.estimateAt(9999, sample));

	compensation.update(20000, 0.5f, 80.f, 100.f, 0);
	compensation.update(30000, NAN, 80.f, 100.f, 0);
	EXPECT_FALSE(compensation.estimateAt(30000, sample));

	compensation.update(40000, 0.5f, 80.f, 100.f, 0);
	ASSERT_TRUE(compensation.estimateAt(40000, sample));
	compensation.reset();
	EXPECT_FALSE(compensation.estimateAt(40000, sample));
}
