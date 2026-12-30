// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include "FlightTaskManualAltitudeSmoothVel.hpp"
#include "AkControl.hpp"
#include <lib/weather_vane/WeatherVane.hpp>
#include <motion_planning/ManualVelocitySmoothingXY.hpp>

/** Horizontal velocity from manual sticks, retaining the normal smoothed vertical controller. */
class FlightTaskManualVelocityXY : public FlightTaskManualAltitudeSmoothVel
{
public:
	bool activate(const trajectory_setpoint_s &last_setpoint) override;
	bool updateInitialize() override;
	bool update() override;

	void beginFirstPosition() { _ak.beginFirstPosition(); }
	bool akActive() const { return _ak.active() || _reset_after_ak; }

private:
	void _updateSetpoints() override;
	void _trackVelocity(const matrix::Vector2f &target, float limit, bool centered);
	void _resetTracking();
	AkControl _ak;
	bool _reset_after_ak{false};

	void _updateXYSetpoint() override;
	void _ekfResetHandlerPositionXY(const matrix::Vector2f &delta_xy) override;
	float _speedLimit() const;

	ManualVelocitySmoothingXY _smoothing_xy;
	WeatherVane _weathervane{this};

	DEFINE_PARAMETERS_CUSTOM_PARENT(FlightTaskManualAltitudeSmoothVel,
					(ParamInt<px4::params::MPC_AK_CH>) _param_ak_channel,
					(ParamInt<px4::params::RC_MAP_FLTMODE>) _param_mode_channel,
					(ParamInt<px4::params::SENS_IMU_MODE>) _param_imu_mode,
					(ParamFloat<px4::params::MPC_MAN_Y_MAX>) _param_yaw_max,
					(ParamFloat<px4::params::MPC_VEL_MANUAL>) _param_mpc_vel_manual,
					(ParamFloat<px4::params::MPC_VEL_MAN_SIDE>) _param_mpc_vel_man_side,
					(ParamFloat<px4::params::MPC_VEL_MAN_BACK>) _param_mpc_vel_man_back,
					(ParamFloat<px4::params::MPC_ACC_HOR_MAX>) _param_mpc_acc_hor_max,
					(ParamFloat<px4::params::MPC_ACC_HOR>) _param_mpc_acc_hor
				       )
};
