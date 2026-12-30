// SPDX-License-Identifier: BSD-3-Clause
#include <px4_platform_common/time.h>
#include <gtest/gtest.h>
#include <lib/parameters/param.h>
#include <uORB/Publication.hpp>
#include <uORB/topics/manual_control_setpoint.h>
#include "FlightTaskManualVelocityXY.hpp"

class FixedStepTask : public FlightTaskManualVelocityXY
{
public:
	bool step()
	{
		if (!updateInitialize()) {
			return false;
		}

		_deltatime = 0.01f;
		return update();
	}
};

class ManualVelocityXYTest : public ::testing::Test
{
protected:
	void SetUp() override
	{
		param_control_autosave(false);
		configure("MPC_VEL_MANUAL", 10.f);
		configure("MAN_DEADZONE", 0.1f);
		configure("MPC_ACC_HOR", 3.f);
		const int32_t terrain = 2;
		ASSERT_EQ(param_set(param_find("MPC_ALT_MODE"), &terrain), 0);
		rc.valid = true;
		rc.data_source = rc.SOURCE_RC;
		pos.xy_valid = pos.v_xy_valid = pos.z_valid = pos.v_z_valid = true;
		pos.z = -1.f;
		pos.dist_bottom_valid = true;
		pos.dist_bottom = 1.f;
		pos.vxy_max = 1.f;
		pos.hagl_min = pos.hagl_max_z = pos.hagl_max_xy = NAN;
	}

	void TearDown() override
	{
		for (auto name : {"MPC_VEL_MANUAL", "MAN_DEADZONE", "MPC_ACC_HOR", "MPC_ALT_MODE", "MPC_VEL_MAN_SIDE", "MPC_VEL_MAN_BACK"}) {
			param_reset(param_find(name));
		}
	}

	void configure(const char *name, float value)
	{
		ASSERT_EQ(param_set(param_find(name), &value), 0);
	}

	void publish()
	{
		rc.timestamp = rc.timestamp_sample = pos.timestamp = pos.timestamp_sample = hrt_absolute_time();
		ASSERT_TRUE(pos_pub.publish(pos));
		ASSERT_TRUE(rc_pub.publish(rc));
	}

	void start()
	{
		task.handleParameterUpdate();
		publish();
		ASSERT_TRUE(task.updateInitialize());
		ASSERT_TRUE(task.activate(FlightTask::empty_trajectory_setpoint));
	}

	void run(int steps)
	{
		for (int i = 0; i < steps; ++i) {
			publish();
			ASSERT_TRUE(task.step());
		}

		sp = task.getTrajectorySetpoint();
	}

	vehicle_local_position_s pos{};
	manual_control_setpoint_s rc{};
	trajectory_setpoint_s sp{};
	uORB::Publication<vehicle_local_position_s> pos_pub{ORB_ID(vehicle_local_position)};
	uORB::Publication<manual_control_setpoint_s> rc_pub{ORB_ID(manual_control_setpoint)};
	FixedStepTask task;
};

TEST_F(ManualVelocityXYTest, MovingEntryAndCenteredBraking)
{
	pos.vx = 0.8f;
	start();
	run(1);
	EXPECT_NEAR(sp.velocity[0], 0.8f, 1e-3f);
	EXPECT_FALSE(PX4_ISFINITE(sp.position[0]));
	auto previous = FlightTask::empty_trajectory_setpoint;
	previous.velocity[0] = -0.65f;
	previous.velocity[1] = 0.f;
	ASSERT_TRUE(task.activate(previous));
	run(1);
	EXPECT_NEAR(sp.velocity[0], -0.65f, 1e-3f);
}

TEST_F(ManualVelocityXYTest, ExistingManualLimitAndOpticalFlowLimit)
{
	pos.vxy_max = NAN;
	start();
	rc.pitch = 1.f;
	run(400);
	EXPECT_FLOAT_EQ(sp.velocity[0], 10.f);
	pos.vxy_max = 2.8f;
	run(1);
	EXPECT_NEAR(sp.velocity[0], 2.8f, 1e-5f);
	rc.pitch = 0.55f;
	run(100);
	EXPECT_NEAR(sp.velocity[0], 1.4f, 1e-5f);
}

TEST_F(ManualVelocityXYTest, ProportionalVelocityNoDisplacementTarget)
{
	start();
	rc.pitch = 0.55f; // Half of the usable travel after dead zone.
	run(2);
	EXPECT_GT(sp.velocity[0], 0.f);
	EXPECT_LE(sp.velocity[0], 0.03f);
	EXPECT_NEAR(sp.acceleration[0], 0.08f, 1e-4f);
	run(60);
	EXPECT_NEAR(sp.velocity[0], 0.5f, 1e-5f);
	EXPECT_NEAR(sp.velocity[1], 0.f, 1e-5f);
	EXPECT_NEAR(sp.acceleration[0], 0.f, 1e-4f);
	EXPECT_NEAR(sp.acceleration[1], 0.f, 1e-4f);
	EXPECT_TRUE(PX4_ISFINITE(sp.position[2]));
	pos.x = 12.f;
	run(200);
	EXPECT_NEAR(sp.velocity[0], 0.5f, 1e-5f);
	EXPECT_FALSE(PX4_ISFINITE(sp.position[0]));
	EXPECT_FALSE(PX4_ISFINITE(sp.position[1]));
}

TEST_F(ManualVelocityXYTest, BrakeCaptureDriftAndEstimatorReset)
{
	start();
	rc.roll = -1.f;
	run(110);
	EXPECT_FLOAT_EQ(sp.velocity[1], -1.f);
	rc.roll = 0.05f;
	pos.vy = -0.9f;
	run(110);
	EXPECT_NEAR(sp.velocity[1], 0.f, 1e-5f);
	EXPECT_FALSE(PX4_ISFINITE(sp.position[1]));
	pos.vy = 0.4f;
	pos.y = -2.f;
	run(1);
	EXPECT_FLOAT_EQ(sp.position[1], -2.f);
	pos.vy = 0.05f;
	run(1); // Terrain hold engages only below half the horizontal capture speed.
	EXPECT_NEAR(sp.position[2], -1.f, 1e-5f);
	pos.y = -1.8f;
	pos.dist_bottom = 0.9f;
	run(1);
	EXPECT_FLOAT_EQ(sp.position[1], -2.f);
	EXPECT_NEAR(sp.position[2], -1.1f, 1e-5f);
	pos.xy_reset_counter++;
	pos.delta_xy[1] = 5.f;
	pos.y += 5.f;
	run(2);
	EXPECT_FLOAT_EQ(sp.position[1], 3.f);
	rc.roll = 1.f;
	run(110);
	EXPECT_FALSE(PX4_ISFINITE(sp.position[1]));
	EXPECT_FLOAT_EQ(sp.velocity[1], 1.f);
}

TEST_F(ManualVelocityXYTest, DiagonalAndImmediateEstimatorLimit)
{
	start();
	rc.roll = rc.pitch = 1.f;
	run(110);
	EXPECT_NEAR(sp.velocity[0], 1.f / M_SQRT2_F, 1e-5f);
	EXPECT_NEAR(sp.velocity[1], 1.f / M_SQRT2_F, 1e-5f);
	pos.vxy_max = 0.25f;
	run(1);
	EXPECT_NEAR(hypotf(sp.velocity[0], sp.velocity[1]), 0.25f, 1e-5f);
	pos.vxy_max = 0.f;
	run(1);
	EXPECT_FLOAT_EQ(sp.velocity[0], 0.f);
	EXPECT_NEAR(sp.velocity[1], 0.f, 1e-5f);
}

TEST_F(ManualVelocityXYTest, DirectionLimitsAndHeading)
{
	configure("MPC_VEL_MAN_BACK", 4.5f);
	configure("MPC_VEL_MAN_SIDE", 2.5f);
	pos.heading = pos.unaided_heading = M_PI_2_F;
	start();
	rc.pitch = -1.f;
	run(110);
	EXPECT_NEAR(sp.velocity[0], 0.f, 1e-5f);
	EXPECT_NEAR(sp.velocity[1], -0.45f, 1e-5f);
	rc.pitch = 0.f;
	rc.roll = 1.f;
	run(110);
	EXPECT_NEAR(sp.velocity[0], -0.25f, 1e-5f);
	EXPECT_NEAR(sp.velocity[1], 0.f, 1e-5f);
}

TEST_F(ManualVelocityXYTest, VerticalSmoothingAndFlowCeiling)
{
	pos.vxy_max = 4.f;
	pos.hagl_max_xy = 2.f;
	pos.dist_bottom = 2.f;
	start();
	rc.throttle = rc.pitch = 1.f;
	run(200);
	EXPECT_NEAR(sp.velocity[0], 2.f, 1e-4f);
	EXPECT_NEAR(sp.velocity[2], 0.f, 1e-4f);
	pos.dist_bottom = 1.f;
	run(1);
	EXPECT_TRUE(PX4_ISFINITE(sp.acceleration[2]));
	EXPECT_GT(sp.velocity[2], -0.1f);
	run(100);
	EXPECT_LT(sp.velocity[2], -0.1f);
}

TEST_F(ManualVelocityXYTest, ReverseAndBrakeWithChangingFlowLimit)
{
	start();

	for (int i = 0; i < 380; ++i) {
		rc.pitch = (i < 120) ? 1.f : ((i < 240) ? -1.f : 0.f);
		rc.roll = (i < 180) ? 0.9f : 0.f;
		pos.vxy_max = (i < 160) ? 3.f : 0.85f;
		run(1);
		ASSERT_LE(hypotf(sp.velocity[0], sp.velocity[1]), pos.vxy_max + 1e-5f);
		ASSERT_LE(hypotf(sp.acceleration[0], sp.acceleration[1]), (i < 240 ? 3.f : 5.f) + 1e-5f);

		if (i < 240) {
			EXPECT_FALSE(PX4_ISFINITE(sp.position[0]));
		}
	}

	EXPECT_NEAR(sp.velocity[0], 0.f, 1e-5f);
	EXPECT_NEAR(sp.velocity[1], 0.f, 1e-5f);
	EXPECT_TRUE(PX4_ISFINITE(sp.position[0]));
	EXPECT_TRUE(PX4_ISFINITE(sp.position[1]));
}

TEST_F(ManualVelocityXYTest, RejectInvalidInputs)
{
	start();
	rc.valid = false;
	publish();
	EXPECT_FALSE(task.updateInitialize());
	rc.valid = true;
	pos.v_xy_valid = false;
	publish();
	EXPECT_FALSE(task.updateInitialize());
	pos.v_xy_valid = true;
	pos.xy_valid = false;
	publish();
	EXPECT_FALSE(task.updateInitialize());
	pos.xy_valid = true;
	pos.vx = NAN;
	publish();
	EXPECT_FALSE(task.updateInitialize());
}

TEST_F(ManualVelocityXYTest, Log34NeutralThrottleCapturesAltitudeWithoutRange)
{
	// Real RC offsets. Exercise startup before the first parameter update.
	rc.roll = -1.206e-7f;
	rc.pitch = 0.0023865143f;
	rc.yaw = -0.045345947f;
	rc.throttle = -0.004784743f;
	pos.dist_bottom_valid = false;
	pos.dist_bottom = NAN;
	publish();
	ASSERT_TRUE(task.updateInitialize());
	ASSERT_TRUE(task.activate(FlightTask::empty_trajectory_setpoint));
	run(150);
	ASSERT_TRUE(PX4_ISFINITE(sp.position[2]));
	EXPECT_NEAR(sp.position[2], -1.f, 1e-4f);
	EXPECT_NEAR(sp.velocity[2], 0.f, 1e-6f);
	EXPECT_NEAR(sp.yawspeed, 0.f, 1e-6f);
	ASSERT_TRUE(PX4_ISFINITE(sp.position[0]));
	ASSERT_TRUE(PX4_ISFINITE(sp.position[1]));
	pos.z = -1.45f;
	run(50);
	EXPECT_NEAR(sp.position[2], -1.f, 1e-4f);
	rc.throttle = 0.4f;
	run(80);
	EXPECT_LT(sp.velocity[2], -0.1f);
	EXPECT_FALSE(PX4_ISFINITE(sp.position[2]));
	rc.throttle = -0.004784743f;
	run(180);
	EXPECT_NEAR(sp.position[2], pos.z, 1e-4f);
}

class AkControlTest : public ManualVelocityXYTest
{
protected:
	void SetUp() override
	{
		ManualVelocityXYTest::SetUp();
		const int32_t channel = 8, single = 1, mode = 6;
		ASSERT_EQ(param_set(param_find("MPC_AK_CH"), &channel), 0);
		ASSERT_EQ(param_set(param_find("RC_MAP_FLTMODE"), &mode), 0);
		ASSERT_EQ(param_set(param_find("SENS_IMU_MODE"), &single), 0);
		pos.dist_bottom_sensor_bitfield = pos.DIST_BOTTOM_SENSOR_RANGE;
		status.nav_state = status.nav_state_user_intention = status.NAVIGATION_STATE_POSCTL;
		status.arming_state = status.ARMING_STATE_ARMED;
		status.takeoff_time = hrt_absolute_time() - 1000000;
		sw.arm_switch = sw.SWITCH_POS_ON;
		radio.channel_count = 8;
		radio.function[radio.FUNCTION_ARMSWITCH] = 4;
		radio.function[radio.FUNCTION_KILLSWITCH] = 6;
		flow.fused = rng.fused = true;
		rng.observation = pos.dist_bottom;
		cmd.orgpi_flags = cmd.FLAG_ALIVE | cmd.FLAG_CONTROL;
		cmd.alive = cmd.target_valid = true;
		cmd.vx = 3.f;
		cmd.vy = 4.f;
		cmd.z = -1.2f;
		cmd.yaw = 0.4f;
		cmd.valid_since = hrt_absolute_time() - 800000;
		start();
	}

	void TearDown() override
	{
		for (auto name : {"MPC_AK_CH", "RC_MAP_FLTMODE", "SENS_IMU_MODE"}) {
			param_reset(param_find(name));
		}

		ManualVelocityXYTest::TearDown();
	}

	void tick(float level, int count = 1)
	{
		for (int i = 0; i < count; ++i) {
			const auto now = hrt_absolute_time();
			cmd.timestamp = now;
			cmd.timestamp_sample = now - delay;
			radio.channels[7] = level;
			radio.timestamp = sw.timestamp = land.timestamp = status.timestamp = now;
			flow.timestamp_sample = flow.time_last_fuse = flow.timestamp = now;
			rng.timestamp_sample = rng.time_last_fuse = rng.timestamp = now;
			ASSERT_TRUE(radio_pub.publish(radio));
			ASSERT_TRUE(sw_pub.publish(sw));
			ASSERT_TRUE(land_pub.publish(land));
			ASSERT_TRUE(status_pub.publish(status));
			ASSERT_TRUE(flow_pub.publish(flow));
			ASSERT_TRUE(rng_pub.publish(rng));
			ASSERT_TRUE(cmd_pub.publish(cmd));
			run(1);
		}
	}

	void engage()
	{
		tick(-1.f);
		tick(1.f);
		ASSERT_TRUE(task.akActive());
	}

	uint64_t delay{0};
	rc_channels_s radio{};
	manual_control_switches_s sw{};
	vehicle_land_detected_s land{};
	vehicle_status_s status{};
	estimator_aid_source2d_s flow{};
	estimator_aid_source1d_s rng{};
	ak_motion_target_s cmd{};
	uORB::Publication<rc_channels_s> radio_pub{ORB_ID(rc_channels)};
	uORB::Publication<manual_control_switches_s> sw_pub{ORB_ID(manual_control_switches)};
	uORB::Publication<vehicle_land_detected_s> land_pub{ORB_ID(vehicle_land_detected)};
	uORB::Publication<vehicle_status_s> status_pub{ORB_ID(vehicle_status)};
	uORB::Publication<estimator_aid_source2d_s> flow_pub{ORB_ID(estimator_aid_src_optical_flow)};
	uORB::Publication<estimator_aid_source1d_s> rng_pub{ORB_ID(estimator_aid_src_rng_hgt)};
	uORB::Publication<ak_motion_target_s> cmd_pub{ORB_ID(ak_motion_target)};
};

TEST_F(AkControlTest, EarthFrameSpeedLimitAbsoluteZAndShortestYaw)
{
	pos.heading = 3.13f;
	cmd.yaw = -3.12f;
	configure("MPC_MAN_Y_MAX", 50.f);
	task.handleParameterUpdate();
	engage();
	EXPECT_GT(sp.yaw, pos.heading);
	EXPECT_LT(sp.position[2], pos.z);
	EXPECT_GT(sp.position[2], cmd.z);
	tick(1.f, 180);
	EXPECT_TRUE(task.akActive());
	EXPECT_NEAR(sp.velocity[0], 0.6f, 1e-4f);
	EXPECT_NEAR(sp.velocity[1], 0.8f, 1e-4f);
	EXPECT_NEAR(sp.position[2], cmd.z, 1e-5f);
	EXPECT_NEAR(sp.yaw, cmd.yaw, 1e-5f);
	pos.dist_bottom = 0.75f;
	tick(1.f, 10);
	EXPECT_NEAR(sp.position[2], cmd.z, 1e-5f);
	tick(-1.f);
	EXPECT_FALSE(task.akActive());
	EXPECT_NEAR(sp.position[2], pos.z, 1e-5f);
	EXPECT_NEAR(sp.yaw, pos.heading, 1e-5f);
	param_reset(param_find("MPC_MAN_Y_MAX"));
}

TEST_F(AkControlTest, HighOnEntryTimeoutAndPilotPriority)
{
	tick(1.f, 10);
	EXPECT_FALSE(task.akActive());
	engage();
	delay = cmd.TIMEOUT_US;
	tick(1.f);
	EXPECT_FALSE(task.akActive());
	delay = 0;
	cmd.valid_since = hrt_absolute_time() - 600000;
	tick(1.f);
	EXPECT_TRUE(task.akActive());
	engage();
	rc.roll = -0.3f;
	tick(1.f);
	EXPECT_FALSE(task.akActive());
	rc.roll = 0.f;
	tick(1.f);
	EXPECT_FALSE(task.akActive());
	engage();
	cmd.valid_since = hrt_absolute_time();
	tick(1.f);
	EXPECT_FALSE(task.akActive());
	cmd.valid_since = hrt_absolute_time() - 600000;
	engage();
	cmd.orgpi_flags = cmd.FLAG_ALIVE;
	tick(1.f);
	EXPECT_FALSE(task.akActive());
}

TEST_F(AkControlTest, FlightAndEstimatorInterlocks)
{
	engage();
	pos.z_reset_counter++;
	tick(1.f, 2);
	EXPECT_FALSE(task.akActive());
	engage();
	flow.fused = false;
	tick(1.f);
	EXPECT_FALSE(task.akActive());
	flow.fused = true;
	engage();
	pos.dead_reckoning = true;
	tick(1.f);
	EXPECT_FALSE(task.akActive());
	pos.dead_reckoning = false;
	engage();
	sw.kill_switch = sw.SWITCH_POS_ON;
	tick(1.f);
	EXPECT_FALSE(task.akActive());
	sw.kill_switch = sw.SWITCH_POS_OFF;
	engage();
	status.failsafe = true;
	tick(1.f);
	EXPECT_FALSE(task.akActive());
	status.failsafe = false;
	engage();
	radio.signal_lost = true;
	tick(1.f);
	EXPECT_FALSE(task.akActive());
	radio.signal_lost = false;
	land.landed = true;
	tick(-1.f);
	tick(1.f);
	EXPECT_FALSE(task.akActive());
	land.landed = false;
	status.arming_state = status.ARMING_STATE_DISARMED;
	tick(-1.f);
	tick(1.f);
	EXPECT_FALSE(task.akActive());
}

TEST_F(AkControlTest, WaitAcrossIntermediateSwitchAndRepeatedWithdrawals)
{
	cmd.orgpi_flags = cmd.FLAG_ALIVE;
	cmd.target_valid = false;
	cmd.valid_since = 0;
	tick(-0.81f);
	tick(0.f, 3);
	tick(0.866f);
	EXPECT_FALSE(task.akActive());

	for (int i = 0; i < 3; ++i) {
		cmd.orgpi_flags = cmd.FLAG_ALIVE | cmd.FLAG_CONTROL;
		cmd.target_valid = true;
		cmd.valid_since = hrt_absolute_time() - 300000;
		tick(0.866f);
		EXPECT_FALSE(task.akActive());
		cmd.valid_since = hrt_absolute_time() - 550000;
		tick(0.866f);
		EXPECT_TRUE(task.akActive());
		cmd.orgpi_flags = cmd.FLAG_ALIVE;
		cmd.target_valid = false;
		cmd.valid_since = 0;
		tick(0.866f);
		EXPECT_FALSE(task.akActive());
	}
}

TEST_F(AkControlTest, CancelPendingRequestOnOverrideFaultOrSwitchRelease)
{
	for (int i = 0; i < 5; ++i) {
		cmd.target_valid = false;
		tick(-1.f);
		tick(1.f);
		EXPECT_FALSE(task.akActive());
		rc.pitch = i == 0 ? 0.5f : 0.f;
		radio.signal_lost = i == 1;
		flow.fused = i != 2;
		status.failsafe = i == 3;
		tick(i == 4 ? 0.f : 1.f);
		rc.pitch = 0.f;
		radio.signal_lost = false;
		flow.fused = true;
		status.failsafe = false;
		cmd.target_valid = true;
		tick(1.f);
		EXPECT_FALSE(task.akActive());
		engage();
	}
}

TEST_F(AkControlTest, EarlySwitchRequiresNewPositionWindow)
{
	task.beginFirstPosition();
	tick(0.866f);
	EXPECT_FALSE(task.akActive());

	for (int i = 0; i < 6; ++i) {
		px4_usleep(88000);
		delay = 100000;
		tick(1.f);
	}

	// A sample less than 500 ms after entry must not count.
	delay = 100000;
	tick(0.866f);
	EXPECT_FALSE(task.akActive());
	delay = 0;
	tick(0.866f);
	ASSERT_TRUE(task.akActive());
	rc.roll = 0.5f;
	tick(0.866f);
	rc.roll = 0.f;
	tick(0.866f);
	EXPECT_FALSE(task.akActive());
	start();
	tick(0.866f);
	EXPECT_FALSE(task.akActive());
	engage();
}

TEST_F(AkControlTest, EarlySwitchWithdrawalRestartsTimer)
{
	task.beginFirstPosition();
	cmd.target_valid = false;
	tick(1.f);

	for (int i = 0; i < 6; ++i) {
		px4_usleep(88000);
		tick(1.f);
	}

	cmd.target_valid = true;
	cmd.valid_since = hrt_absolute_time() - 300000;
	tick(1.f);
	EXPECT_FALSE(task.akActive());
	cmd.valid_since = hrt_absolute_time() - 505000;
	tick(1.f);
	EXPECT_TRUE(task.akActive());
}

TEST_F(AkControlTest, EarlyRequestCancelledByFault)
{
	task.beginFirstPosition();
	tick(1.f);
	radio.signal_lost = true;
	tick(1.f);
	radio.signal_lost = false;

	for (int i = 0; i < 6; ++i) {
		px4_usleep(88000);
		tick(1.f);
	}

	tick(1.f);
	EXPECT_FALSE(task.akActive());
	engage();
}

TEST_F(AkControlTest, InitialEkfSelectionIsNotAnInFlightSwitch)
{
	const int32_t multi = 0;
	ASSERT_EQ(param_set(param_find("SENS_IMU_MODE"), &multi), 0);
	task.handleParameterUpdate();
	uORB::Publication<estimator_selector_status_s> selector_pub{ORB_ID(estimator_selector_status)};
	estimator_selector_status_s selector{};
	selector.timestamp = hrt_absolute_time();
	selector.healthy[0] = true;
	selector.instance_changed_count = 1;
	ASSERT_TRUE(selector_pub.publish(selector));
	task.beginFirstPosition();
	tick(1.f);

	for (int i = 0; i < 6; ++i) {
		px4_usleep(88000);
		tick(1.f);
	}

	ASSERT_TRUE(task.akActive());
	selector.timestamp = hrt_absolute_time();
	selector.instance_changed_count++;
	ASSERT_TRUE(selector_pub.publish(selector));
	tick(1.f, 2);
	EXPECT_FALSE(task.akActive());
	engage();
}

TEST_F(AkControlTest, BriefRejectionPausesThenReacquires)
{
	engage();
	flow.innovation_rejected = true;
	tick(1.f);
	EXPECT_FALSE(task.akActive());
	px4_usleep(61000);
	flow.innovation_rejected = false;
	tick(1.f);

	for (int i = 0; i < 6; ++i) {
		px4_usleep(70000);
		tick(1.f);
		EXPECT_FALSE(task.akActive());
	}

	px4_usleep(95000);
	tick(1.f);
	EXPECT_TRUE(task.akActive());
}

TEST_F(AkControlTest, WaitingForStreamSurvivesBriefRangeLoss)
{
	tick(-1.f);
	cmd.target_valid = false;
	tick(1.f);
	rng.fused = false;
	tick(1.f);
	rng.fused = true;
	tick(1.f);

	for (int i = 0; i < 8; ++i) {
		px4_usleep(70000);
		tick(1.f);
		EXPECT_FALSE(task.akActive());
	}

	cmd.target_valid = true;
	cmd.valid_since = hrt_absolute_time() - 400000;
	tick(1.f);
	EXPECT_FALSE(task.akActive());
	cmd.valid_since = hrt_absolute_time() - 510000;
	tick(1.f);
	EXPECT_TRUE(task.akActive());
}

TEST_F(AkControlTest, ProlongedLossAndPilotVetoRequireSwitchCycle)
{
	for (int i = 0; i < 5; ++i) {
		engage();
		flow.fused = false;
		tick(1.f);
		EXPECT_FALSE(task.akActive());

		if (i == 0) {
			for (int j = 0; j < 3; ++j) {
				px4_usleep(73000);
				tick(1.f);
			}
		}

		rc.pitch = i == 1 ? 0.6f : 0.f;
		radio.signal_lost = i == 2;
		pos.dead_reckoning = i == 3;
		status.failsafe = i == 4;
		tick(1.f);
		rc.pitch = 0.f;
		radio.signal_lost = pos.dead_reckoning = status.failsafe = false;
		flow.fused = true;
		tick(1.f);

		for (int j = 0; j < 8; ++j) {
			px4_usleep(70000);
			tick(1.f);
			EXPECT_FALSE(task.akActive());
		}
	}

	engage();
}

TEST_F(AkControlTest, RepeatedLossRestartsRecoveryAndOffCancels)
{
	engage();
	flow.fused = false;
	tick(1.f);
	flow.fused = true;
	tick(1.f);

	for (int i = 0; i < 5; ++i) {
		px4_usleep(70000);
		tick(1.f);
	}

	rng.innovation_rejected = true;
	tick(1.f);
	rng.innovation_rejected = false;
	tick(1.f);

	for (int i = 0; i < 5; ++i) {
		px4_usleep(70000);
		tick(1.f);
		EXPECT_FALSE(task.akActive());
	}

	tick(-1.f);
	EXPECT_FALSE(task.akActive());
	engage();
}
