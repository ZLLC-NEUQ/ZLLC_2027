// SPDX-License-Identifier: BSD-3-Clause
#include <gtest/gtest.h>
#include <uORB/Publication.hpp>
#include <uORB/PublicationMulti.hpp>
#include <lib/parameters/param.h>
#include <px4_platform_common/time.h>

#include "OpticalFlowTakeoff.hpp"
#include "UserModeIntention.hpp"
#include <uORB/topics/vehicle_angular_velocity.h>
#include <uORB/topics/vehicle_attitude.h>

using namespace time_literals;
using Result = OpticalFlowTakeoff::Result;

class OpticalFlowTakeoffTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		param_control_autosave(false);
		const int32_t altitude = 1;
		ASSERT_EQ(param_set(param_find("COM_FLTMODE6"), &altitude), 0);
		status.vehicle_type = status.VEHICLE_TYPE_ROTARY_WING;
		status.arming_state = status.ARMING_STATE_ARMED;
		status.latest_arming_reason = status.ARM_DISARM_REASON_RC_SWITCH;
		status.nav_state = status.nav_state_user_intention = status.NAVIGATION_STATE_ALTCTL;
		rc.valid = true;
		rc.data_source = rc.SOURCE_RC;
		sw.mode_slot = sw.MODE_SLOT_6;
		sw.arm_switch = sw.SWITCH_POS_ON;
		pos.xy_valid = pos.v_xy_valid = pos.z_valid = pos.v_z_valid = true;
		pos.dist_bottom_valid = true;
		pos.dist_bottom_sensor_bitfield = pos.DIST_BOTTOM_SENSOR_RANGE;
		pos.dist_bottom = flow.distance_m = rng.observation = 0.33f;
		flow.quality = 140;
		flow.min_ground_distance = 0.08f;
		flow.max_ground_distance = 6.f;
		flow.integration_timespan_us = 20740;
		sel.instances_available = 2;
		sel.healthy[0] = sel.healthy[1] = true;
		of.fused = rng.fused = true;
		start();
		ASSERT_TRUE(takeoff.active());
	}

	void TearDown() override
	{
		param_reset(param_find("COM_FLTMODE6"));
		param_reset(param_find("COM_FLTMODE4"));
	}

	void start(int slot = 6)
	{
		land.landed = true;
		land.timestamp = hrt_absolute_time();
		status.takeoff_time = 0;
		sw.timestamp = land.timestamp;
		sw_pub.publish(sw);
		takeoff.onArm(slot, status, land);
	}

	void lift()
	{
		land.landed = false;
		status.takeoff_time = hrt_absolute_time() - 500_ms;
	}

	Result tick()
	{
		const hrt_abstime now = hrt_absolute_time();
		land.timestamp = sw.timestamp = sel.timestamp = now;
		rc.timestamp_sample = rc.timestamp = now;
		pos.timestamp = pos.timestamp_sample = now;
		flow.timestamp = flow.timestamp_sample = now - flow_age;
		of.timestamp = rng.timestamp = now;
		of.timestamp_sample = of.time_last_fuse = now - fusion_age;
		rng.timestamp_sample = rng.time_last_fuse = now - 200_ms;
		sw_pub.publish(sw);
		rc_pub.publish(rc);
		pos_pub.publish(pos);
		flow_pub.publish(flow);
		sel_pub.publish(sel);
		of_pub.publish(of);
		rng_pub.publish(rng);
		return takeoff.update(status, land, flags, allowed, multi);
	}

	Result runFor(hrt_abstime duration)
	{
		const hrt_abstime start_time = hrt_absolute_time();
		Result result;

		do {
			result = tick();

			if (result != Result::Waiting) {
				break;
			}

			px4_usleep(20000);
		} while (hrt_elapsed_time(&start_time) < duration);

		return result;
	}

	vehicle_status_s status{};
	vehicle_land_detected_s land{};
	failsafe_flags_s flags{};
	manual_control_setpoint_s rc{};
	manual_control_switches_s sw{};
	vehicle_local_position_s pos{};
	vehicle_optical_flow_s flow{};
	estimator_selector_status_s sel{};
	estimator_aid_source2d_s of{};
	estimator_aid_source1d_s rng{};
	bool allowed{true};
	bool multi{true};
	hrt_abstime fusion_age{200_ms};
	hrt_abstime flow_age{};
	uORB::Publication<manual_control_switches_s> sw_pub{ORB_ID(manual_control_switches)};
	uORB::Publication<manual_control_setpoint_s> rc_pub{ORB_ID(manual_control_setpoint)};
	uORB::Publication<vehicle_local_position_s> pos_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<vehicle_optical_flow_s> flow_pub{ORB_ID(vehicle_optical_flow)};
	uORB::Publication<estimator_selector_status_s> sel_pub{ORB_ID(estimator_selector_status)};
	uORB::PublicationMulti<estimator_aid_source2d_s> of_pub{ORB_ID(estimator_aid_src_optical_flow)};
	uORB::PublicationMulti<estimator_aid_source1d_s> rng_pub{ORB_ID(estimator_aid_src_rng_hgt)};
	OpticalFlowTakeoff takeoff;
};

TEST_F(OpticalFlowTakeoffTest, OnlyManualGroundArmInExplicitAltitudeSlot)
{
	start(0);
	EXPECT_FALSE(takeoff.active());
	start(7);
	EXPECT_FALSE(takeoff.active());
	const int32_t position = 2;
	ASSERT_EQ(param_set(param_find("COM_FLTMODE6"), &position), 0);
	start();
	EXPECT_FALSE(takeoff.active());
	const int32_t altitude = 1;
	ASSERT_EQ(param_set(param_find("COM_FLTMODE6"), &altitude), 0);
	status.latest_arming_reason = status.ARM_DISARM_REASON_COMMAND_EXTERNAL;
	start();
	EXPECT_FALSE(takeoff.active());
	status.latest_arming_reason = status.ARM_DISARM_REASON_RC_SWITCH;
	status.nav_state_user_intention = status.NAVIGATION_STATE_POSCTL;
	start();
	EXPECT_FALSE(takeoff.active());
	status.nav_state_user_intention = status.NAVIGATION_STATE_ALTCTL;
	land.landed = false;
	takeoff.onArm(6, status, land);
	EXPECT_FALSE(takeoff.active());
}

TEST_F(OpticalFlowTakeoffTest, StableAfterLiftoffThenOneRequestOnly)
{
	EXPECT_EQ(runFor(1100_ms), Result::Waiting);
	lift();
	EXPECT_EQ(runFor(550_ms), Result::Waiting);
	EXPECT_EQ(runFor(800_ms), Result::RequestPosition);
	EXPECT_FALSE(takeoff.active());
	EXPECT_EQ(tick(), Result::Cancelled);
}

TEST_F(OpticalFlowTakeoffTest, StaleFusionAndPilotInputResetDwell)
{
	lift();
	EXPECT_EQ(runFor(650_ms), Result::Waiting);
	fusion_age = 500_ms;
	EXPECT_EQ(tick(), Result::Waiting);
	fusion_age = 200_ms;
	EXPECT_EQ(runFor(650_ms), Result::Waiting);
	rc.roll = 0.2f;
	EXPECT_EQ(tick(), Result::Waiting);
	rc.roll = 0.f;
	EXPECT_EQ(runFor(650_ms), Result::Waiting);
	sel.instance_changed_count++;
	EXPECT_EQ(runFor(650_ms), Result::Waiting);
	pos.xy_reset_counter++;
	EXPECT_EQ(runFor(650_ms), Result::Waiting);
	EXPECT_EQ(runFor(700_ms), Result::RequestPosition);
}

TEST_F(OpticalFlowTakeoffTest, RequireSelectedInstanceAndBothFusions)
{
	lift();
	sel.primary_instance = 1;
	EXPECT_EQ(runFor(1100_ms), Result::Waiting);
	uORB::PublicationMulti<estimator_aid_source2d_s> of1{ORB_ID(estimator_aid_src_optical_flow)};
	uORB::PublicationMulti<estimator_aid_source1d_s> rng1{ORB_ID(estimator_aid_src_rng_hgt)};
	const hrt_abstime start_time = hrt_absolute_time();
	Result result{Result::Waiting};

	while (result == Result::Waiting && hrt_elapsed_time(&start_time) < 1500_ms) {
		auto second_flow = of;
		auto second_range = rng;
		second_flow.estimator_instance = second_range.estimator_instance = 1;
		ASSERT_TRUE(of1.publish(second_flow));
		ASSERT_TRUE(rng1.publish(second_range));
		result = tick();
		px4_usleep(20000);
	}

	EXPECT_EQ(result, Result::RequestPosition);
}

TEST_F(OpticalFlowTakeoffTest, InvalidSamplesNeverSatisfyDwell)
{
	lift();
	multi = false;
	allowed = false;
	EXPECT_EQ(runFor(1100_ms), Result::Waiting);
	allowed = true;
	flow_age = 200_ms;
	EXPECT_EQ(runFor(1100_ms), Result::Waiting);
	flow_age = 0;
	rng.fused = false;
	EXPECT_EQ(runFor(1100_ms), Result::Waiting);
	rng.fused = true;
	pos.dead_reckoning = true;
	EXPECT_EQ(runFor(1100_ms), Result::Waiting);
	pos.dead_reckoning = false;
	pos.dist_bottom = 0.02f;
	EXPECT_EQ(runFor(1100_ms), Result::Waiting);
	pos.dist_bottom = 0.33f;
	pos.vy = NAN;
	EXPECT_EQ(runFor(1100_ms), Result::Waiting);
	pos.vy = 0.f;
	EXPECT_EQ(runFor(1300_ms), Result::RequestPosition);
}

TEST_F(OpticalFlowTakeoffTest, ManualOverrideLossAndLandingLatchOff)
{
	lift();
	sw.mode_slot = 4;
	EXPECT_EQ(tick(), Result::Cancelled);
	sw.mode_slot = 6;
	EXPECT_EQ(tick(), Result::Cancelled);
	start();
	lift();
	sw.arm_switch = sw.SWITCH_POS_OFF;
	EXPECT_EQ(tick(), Result::Cancelled);
	sw.arm_switch = sw.SWITCH_POS_ON;
	start();
	lift();
	status.failsafe = true;
	EXPECT_EQ(tick(), Result::Cancelled);
	status.failsafe = false;
	start();
	lift();
	flags.manual_control_signal_lost = true;
	EXPECT_EQ(tick(), Result::Cancelled);
	flags.manual_control_signal_lost = false;
	start();
	lift();
	rc.data_source = rc.SOURCE_MAVLINK_0;
	EXPECT_EQ(tick(), Result::Cancelled);
	rc.data_source = rc.SOURCE_RC;
	start();
	lift();
	land.landed = true;
	EXPECT_EQ(tick(), Result::Cancelled);
	start();
	lift();
	status.takeoff_time = hrt_absolute_time() - 11_s;
	EXPECT_EQ(tick(), Result::TimedOut);
	EXPECT_FALSE(takeoff.active());
}

TEST_F(OpticalFlowTakeoffTest, AcceptedModeRespectsHealthAndRestoresAltitude)
{
	HealthAndArmingChecks checks(nullptr, status);
	UserModeIntention intention(status, checks, nullptr);
	status.arming_state = status.ARMING_STATE_DISARMED;
	ASSERT_TRUE(intention.change(status.NAVIGATION_STATE_ALTCTL));
	ASSERT_TRUE(intention.getHadModeChangeAndClear());
	status.arming_state = status.ARMING_STATE_ARMED;
	const auto count = intention.requestCount();
	ASSERT_FALSE(intention.change(status.NAVIGATION_STATE_POSCTL));
	EXPECT_NE(intention.requestCount(), count);
	EXPECT_EQ(intention.get(), status.NAVIGATION_STATE_ALTCTL);

	vehicle_attitude_s att{};
	vehicle_angular_velocity_s rates{};
	uORB::Publication<vehicle_attitude_s> att_pub{ORB_ID(vehicle_attitude)};
	uORB::Publication<vehicle_angular_velocity_s> rates_pub{ORB_ID(vehicle_angular_velocity)};
	att.q[0] = 1.f;
	// The estimator health check has its own probation period before canRun() permits Position.
	lift();
	const hrt_abstime started = hrt_absolute_time();
	Result result = Result::Waiting;

	do {
		att.timestamp = rates.timestamp = hrt_absolute_time();
		ASSERT_TRUE(att_pub.publish(att));
		ASSERT_TRUE(rates_pub.publish(rates));
		flags = checks.failsafeFlags();
		allowed = checks.canRun(status.NAVIGATION_STATE_POSCTL);
		result = tick();
		checks.update();
		px4_usleep(20000);
	} while (result == Result::Waiting && hrt_elapsed_time(&started) < 3_s);

	ASSERT_TRUE(checks.canRun(status.NAVIGATION_STATE_POSCTL));
	ASSERT_EQ(result, Result::RequestPosition);
	EXPECT_GE(hrt_elapsed_time(&started), 2_s);
	ASSERT_TRUE(intention.change(status.NAVIGATION_STATE_POSCTL, ModeChangeSource::OpticalFlowTakeoff));
	EXPECT_FALSE(intention.getHadModeChangeAndClear());
	EXPECT_EQ(intention.get(), status.NAVIGATION_STATE_POSCTL);
	status.arming_state = status.ARMING_STATE_DISARMED;
	intention.onDisarm();
	EXPECT_EQ(intention.get(), status.NAVIGATION_STATE_ALTCTL);
}

TEST_F(OpticalFlowTakeoffTest, PositionSlotStagesOnlyAnExplicitGroundSelection)
{
	takeoff.cancel();
	const int32_t mode = 2;
	ASSERT_EQ(param_set(param_find("COM_FLTMODE4"), &mode), 0);
	status.arming_state = status.ARMING_STATE_DISARMED;
	HealthAndArmingChecks checks(nullptr, status);
	UserModeIntention intention(status, checks, nullptr);
	ASSERT_TRUE(intention.change(status.NAVIGATION_STATE_POSCTL));
	sw.mode_slot = sw.MODE_SLOT_4;
	tick();
	auto prepare = [&](int slot, bool selection_allowed = true) {
		return takeoff.prepareGroundMode(slot, status, land, intention, selection_allowed);
	};
	EXPECT_FALSE(prepare(4)); // Boot or GCS intention.
	takeoff.rememberPositionSlot(intention.requestCount());
	EXPECT_FALSE(prepare(4, false)); // External mode replacement.
	EXPECT_FALSE(prepare(6));
	EXPECT_FALSE(prepare(0));
	land.landed = false;
	EXPECT_FALSE(prepare(4));
	land.landed = true;
	status.arming_state = status.ARMING_STATE_ARMED;
	EXPECT_FALSE(prepare(4));
	status.arming_state = status.ARMING_STATE_DISARMED;
	rc.valid = false;
	tick();
	EXPECT_FALSE(prepare(4));
	rc.valid = true;
	tick();
	ASSERT_TRUE(prepare(4));
	EXPECT_EQ(intention.get(), status.NAVIGATION_STATE_ALTCTL);
	const auto requests = intention.requestCount();
	EXPECT_FALSE(prepare(4));
	EXPECT_EQ(intention.requestCount(), requests);
	EXPECT_FALSE(prepare(0));
	EXPECT_EQ(intention.get(), status.NAVIGATION_STATE_POSCTL);
	ASSERT_TRUE(prepare(4));
	ASSERT_TRUE(intention.change(status.NAVIGATION_STATE_POSCTL)); // Independent command.
	EXPECT_FALSE(prepare(4));
	EXPECT_EQ(intention.get(), status.NAVIGATION_STATE_POSCTL);
}

TEST_F(OpticalFlowTakeoffTest, MiddleSlotRestoresAfterDisarm)
{
	const int32_t mode = 2;
	ASSERT_EQ(param_set(param_find("COM_FLTMODE4"), &mode), 0);
	sw.mode_slot = sw.MODE_SLOT_4;
	status.arming_state = status.ARMING_STATE_DISARMED;
	HealthAndArmingChecks checks(nullptr, status);
	UserModeIntention intention(status, checks, nullptr);
	ASSERT_TRUE(intention.change(status.NAVIGATION_STATE_POSCTL));
	takeoff.rememberPositionSlot(intention.requestCount());
	tick();
	ASSERT_TRUE(takeoff.prepareGroundMode(4, status, land, intention, true));
	status.arming_state = status.ARMING_STATE_ARMED;
	takeoff.onArm(4, status, land, takeoff.ownsSelection(intention.requestCount()));
	ASSERT_TRUE(takeoff.active());
	lift();
	pos.dist_bottom = flow.distance_m = rng.observation = 0.101f;
	EXPECT_EQ(runFor(1250_ms), Result::RequestPosition);
	status.arming_state = status.ARMING_STATE_DISARMED;
	status.takeoff_time = 0;
	land.landed = true;
	intention.onDisarm();
	EXPECT_EQ(intention.get(), status.NAVIGATION_STATE_POSCTL);
	ASSERT_TRUE(takeoff.prepareGroundMode(4, status, land, intention, true));
	EXPECT_EQ(intention.get(), status.NAVIGATION_STATE_ALTCTL);
}

TEST_F(OpticalFlowTakeoffTest, AllThreeClearancesMustExceedTenCentimeters)
{
	lift();
	pos.dist_bottom = 0.1f;
	EXPECT_EQ(runFor(1100_ms), Result::Waiting);
	pos.dist_bottom = 0.101f;
	flow.distance_m = 0.1f;
	EXPECT_EQ(runFor(1100_ms), Result::Waiting);
	flow.distance_m = 0.101f;
	rng.observation = 0.1f;
	EXPECT_EQ(runFor(1100_ms), Result::Waiting);
	rng.observation = 0.101f;
	EXPECT_EQ(runFor(1300_ms), Result::RequestPosition);
}
