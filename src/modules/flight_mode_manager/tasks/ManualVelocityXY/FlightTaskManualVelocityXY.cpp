// SPDX-License-Identifier: BSD-3-Clause
#include "FlightTaskManualVelocityXY.hpp"

using namespace matrix;

bool FlightTaskManualVelocityXY::activate(const trajectory_setpoint_s &last_setpoint)
{
	if (!FlightTaskManualAltitudeSmoothVel::activate(last_setpoint)) {
		return false;
	}

	_ak.reset();
	_reset_after_ak = false;
	// Match the previous velocity demand, or actual velocity when coming from Altitude.
	const Vector2f previous(last_setpoint.velocity);
	_smoothing_xy.reset(Vector2f{}, previous.isAllFinite() ? previous : Vector2f(_velocity), _position.xy());
	return true;
}

bool FlightTaskManualVelocityXY::updateInitialize()
{
	const bool valid = FlightTaskManualAltitudeSmoothVel::updateInitialize()
			   && Vector2f(_position).isAllFinite() && Vector2f(_velocity).isAllFinite();

	if (!valid) {
		_reset_after_ak = akActive();
		_ak.reset();
	}

	return valid;
}

bool FlightTaskManualVelocityXY::update()
{
	const auto &pos = _sub_vehicle_local_position.get();
	const bool reset_event = pos.xy_reset_counter != _reset_counters.xy || pos.vxy_reset_counter != _reset_counters.vxy
				 || pos.z_reset_counter != _reset_counters.z || pos.vz_reset_counter != _reset_counters.vz
				 || pos.heading_reset_counter != _reset_counters.heading || pos.dist_bottom_reset_counter != _reset_counters.hagl;
	const bool centered = _sticks.getPitchRollExpo().norm_squared() < FLT_EPSILON * FLT_EPSILON
			      && fabsf(_sticks.getThrottleZeroCenteredExpo()) < FLT_EPSILON && fabsf(_sticks.getYawExpo()) < FLT_EPSILON;
	const bool was_active = akActive();
	const bool active = _ak.update(_param_ak_channel.get(), _param_mode_channel.get(), _param_imu_mode.get() == 0,
				       centered, reset_event, pos);

	if (was_active != active || _reset_after_ak) {
		_resetTracking();
		_reset_after_ak = false;
	}

	// Apply the height ceiling for optical-flow navigation before computing vertical setpoints.
	setMaxDistanceToGround(_sub_vehicle_local_position.get().hagl_max_xy);
	const bool ret = FlightTaskManualAltitudeSmoothVel::update();

	_weathervane.update();

	if (!active && _weathervane.isActive()) {
		_yaw_setpoint = NAN;

		if (Vector2f(_position_setpoint).isAllFinite()) {
			_yawspeed_setpoint += _weathervane.getWeathervaneYawrate();
		}
	}

	return ret;
}

void FlightTaskManualVelocityXY::_resetTracking()
{
	// Never resume an old terrain lock, heading or an AK velocity on transfer.
	_smoothing_xy.reset(Vector2f{}, Vector2f(_velocity), _position.xy());
	_smoothing.reset(0.f, _velocity(2), _position(2));
	_position_setpoint.setNaN();
	_position_setpoint(2) = _position(2);
	_terrain_hold = false;
	_z_setpoint_from_terrain = false;
	_ekfResetHandlerHagl(0.f);
	_stick_yaw.reset(_yaw, _unaided_yaw);
	_yaw_setpoint = _yaw;
	_yawspeed_setpoint = 0.f;
	_setDefaultConstraints();
}

void FlightTaskManualVelocityXY::_updateSetpoints()
{
	if (!_ak.active()) {
		FlightTaskManualAltitudeSmoothVel::_updateSetpoints();
		return;
	}

	const auto &cmd = _ak.target();
	const float limit = _speedLimit();
	Vector2f target{cmd.vx, cmd.vy};

	if (target.norm() > limit) {
		target = target.unit_or_zero() * limit;
	}

	// Already NED. Share manual trajectory limits without rotating through body yaw.
	_trackVelocity(target, limit, target.norm_squared() < FLT_EPSILON * FLT_EPSILON);

	// The wire target is absolute local Z. Bound its slew and the position error
	// with the same near-ground speeds as manual control, independent of terrain hold.
	const auto &pos = _sub_vehicle_local_position.get();
	const float floor = PX4_ISFINITE(pos.hagl_min) ? math::max(pos.hagl_min, 0.10f) : 0.10f;
	float goal = math::min(cmd.z, _position(2) + _dist_to_bottom - floor);

	const float ceilings[] {pos.hagl_max_xy, pos.hagl_max_z};

	for (float ceiling : ceilings) {
		if (PX4_ISFINITE(ceiling)) {
			goal = math::max(goal, _position(2) + _dist_to_bottom - ceiling);
		}
	}

	_setDefaultConstraints();
	_velocity_setpoint(2) = -_constraints.speed_up;
	_respectGroundSlowdown();
	_constraints.speed_up = -_velocity_setpoint(2);
	_velocity_setpoint(2) = _constraints.speed_down;
	_respectGroundSlowdown();
	_constraints.speed_down = _velocity_setpoint(2);

	const float up = _constraints.speed_up;
	const float down = _constraints.speed_down;
	const float z_p = math::max(_param_mpc_z_p.get(), FLT_EPSILON);
	const float step = math::constrain(goal - _position_setpoint(2), -up * _deltatime, down * _deltatime);
	_position_setpoint(2) = math::constrain(_position_setpoint(2) + step, _position(2) - up / z_p, _position(2) + down / z_p);
	_velocity_setpoint(2) = 0.f;
	_acceleration_setpoint(2) = NAN;
	_jerk_setpoint(2) = NAN;

	const float yaw_step = math::radians(_param_yaw_max.get()) * _deltatime;
	_yaw_setpoint = wrap_pi(_yaw_setpoint + math::constrain(wrap_pi(cmd.yaw - _yaw_setpoint), -yaw_step, yaw_step));
	_yawspeed_setpoint = 0.f;
}

float FlightTaskManualVelocityXY::_speedLimit() const
{
	const auto &lpos = _sub_vehicle_local_position.get();
	float limit = math::min(_param_mpc_vel_manual.get(), _param_mpc_xy_vel_max.get());

	if (PX4_ISFINITE(lpos.vxy_max)) {
		limit = math::min(limit, lpos.vxy_max);
	}

	// Match ManualAcceleration near the flow ceiling, without raising a lower pilot or EKF limit.
	constexpr float slowdown_start = 0.8f;
	constexpr float ceiling_speed = 2.f;

	if (lpos.dist_bottom_valid && PX4_ISFINITE(lpos.dist_bottom)
	    && PX4_ISFINITE(lpos.hagl_max_xy) && lpos.hagl_max_xy > FLT_EPSILON && limit > ceiling_speed) {
		const float ratio = math::constrain(lpos.dist_bottom / lpos.hagl_max_xy, slowdown_start, 1.f);
		limit += (ceiling_speed - limit) * ((ratio - slowdown_start) / (1.f - slowdown_start));
	}

	return math::max(0.f, limit);
}

void FlightTaskManualVelocityXY::_updateXYSetpoint()
{
	// Override the altitude task's tilt command while leaving its yaw and Z control intact.
	Vector2f stick{_sticks.getPitchExpo(0.f), _sticks.getRollExpo(0.f)};
	Sticks::limitStickUnitLengthXY(stick);
	const float limit = _speedLimit();
	// Retain the vehicle's configured ratios for sideways and backward motion.
	const float manual = _param_mpc_vel_manual.get();
	const float back = _param_mpc_vel_man_back.get();
	const float side = _param_mpc_vel_man_side.get();

	if (manual > FLT_EPSILON) {
		if (stick(0) < 0.f && back >= 0.f) {
			stick(0) *= math::min(back / manual, 1.f);
		}

		if (side >= 0.f) {
			stick(1) *= math::min(side / manual, 1.f);
		}
	}

	Vector2f target = stick * limit;
	Sticks::rotateIntoHeadingFrameXY(target, _yaw, _yaw_setpoint);

	_trackVelocity(target, limit, stick.norm_squared() < FLT_EPSILON * FLT_EPSILON);
}

void FlightTaskManualVelocityXY::_trackVelocity(const Vector2f &target, float limit, bool centered)
{
	// Use PX4's jerk-limited velocity trajectory and its acceleration feed-forward.
	const float accel_limit = centered ? _param_mpc_acc_hor_max.get() : _param_mpc_acc_hor.get();
	const Vector2f feedback(_velocity_setpoint_feedback);
	_smoothing_xy.setVelSpFeedback(feedback.isAllFinite() ? feedback : Vector2f{});
	_smoothing_xy.setCurrentPositionEstimate(_position.xy());
	_smoothing_xy.setMaxVel(limit);
	_smoothing_xy.setMaxAccel(accel_limit);
	_smoothing_xy.setMaxJerk(_param_mpc_jerk_max.get());
	_smoothing_xy.update(_deltatime, target);

	Vector2f velocity = _smoothing_xy.getCurrentVelocity();
	Vector2f acceleration = _smoothing_xy.getCurrentAcceleration();

	// A falling range-based limit must take effect even before the trajectory settles.
	if (velocity.norm() > limit) {
		const Vector2f direction = velocity.unit_or_zero();
		velocity = direction * limit;
		_smoothing_xy.setCurrentVelocity(velocity);
		acceleration -= direction * math::max(acceleration.dot(direction), 0.f);
	}

	if (acceleration.norm() > accel_limit) {
		acceleration = acceleration.unit_or_zero() * accel_limit;
	}

	_velocity_setpoint.xy() = velocity;
	_acceleration_setpoint.xy() = acceleration;

	// Capture the measured position once both the trajectory and the airframe have slowed.
	const bool stopped = _param_mpc_hold_max_xy.get() <= FLT_EPSILON
			     || Vector2f(_velocity).norm() < _param_mpc_hold_max_xy.get();

	if (!centered) {
		_position_setpoint(0) = _position_setpoint(1) = NAN;

	} else if (!Vector2f(_position_setpoint).isAllFinite() && stopped && _smoothing_xy.getCurrentPosition().isAllFinite()) {
		_position_setpoint.xy() = _position.xy();
	}
}

void FlightTaskManualVelocityXY::_ekfResetHandlerPositionXY(const Vector2f &delta_xy)
{
	if (Vector2f(_position_setpoint).isAllFinite()) {
		_position_setpoint.xy() += delta_xy;
	}
}
