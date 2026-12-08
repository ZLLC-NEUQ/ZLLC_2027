#include "FlightTaskAltitudeCruise.hpp"

#include <cmath>

bool FlightTaskAltitudeCruise::activate(const trajectory_setpoint_s &last_setpoint)
{
	// FlightTask::reActivate() calls activate() on every pre-ramp cycle.
	// A new task instance already starts with empty UART state; do not erase
	// a pending request (or an active climb) during ground reactivation.
	return FlightTaskManualAltitudeSmoothVel::activate(last_setpoint);
}

FlightTaskAltitudeCruise::FlightTaskAltitudeCruise()
{
	_sticks_data_required = false; // disable stick requirement to not report flight task failure when they're lost
}

void FlightTaskAltitudeCruise::reActivate()
{
	FlightTaskManualAltitudeSmoothVel::reActivate();
	_stick_tilt_xy.reset();
}

bool FlightTaskAltitudeCruise::updateInitialize()
{
	// Unlike normal Altitude Cruise, the UART sequence always requires live RC
	// for an immediate mode-switch takeover, even if COM_RCL_EXCEPT is configured.
	_sticks_data_required = _prepared || _auto_active;
	return FlightTaskManualAltitude::updateInitialize();
}

void FlightTaskAltitudeCruise::publishStatus(uint8_t state)
{
	uart_altitude_status_s reply{};
	reply.timestamp = hrt_absolute_time();
	reply.request_id = _request_id;
	reply.state = state;
	reply.target_z = _target_z;
	_uart_status_pub.publish(reply);
}

void FlightTaskAltitudeCruise::processRequest(const uart_altitude_request_s &request,
		const vehicle_status_s &status)
{
	const hrt_abstime now = hrt_absolute_time();

	if (request.request_id == 0 || request.timestamp == 0 || request.timestamp > now
	    || now - request.timestamp > 500000) {
		return;
	}

	if (request.action == uart_altitude_request_s::ACTION_CANCEL) {
		if (_prepared && !_auto_active && request.request_id == _request_id) {
			_prepared = false;
			publishStatus(uart_altitude_status_s::STATE_CANCELLED);
		}

		return;
	}

	if (request.action != uart_altitude_request_s::ACTION_PREPARE) {
		return;
	}

	if (_prepared || _auto_active) {
		return;
	}

	_request_id = request.request_id;
	const bool sticks_centered = _sticks.isAvailable()
		&& _sticks.getPitchRollExpo().length() < 0.12f
		&& fabsf(_sticks.getYawExpo()) < 0.12f
		&& fabsf(_sticks.getThrottleZeroCentered()) < 0.12f;
	const bool ready = status.timestamp != 0 && now >= status.timestamp && now - status.timestamp < 1000000
		&& status.nav_state == vehicle_status_s::NAVIGATION_STATE_ALTITUDE_CRUISE
		&& status.arming_state == vehicle_status_s::ARMING_STATE_DISARMED
		&& status.pre_flight_checks_pass && !status.failsafe
		&& PX4_ISFINITE(_position(2)) && PX4_ISFINITE(_velocity(2)) && PX4_ISFINITE(_yaw)
		&& PX4_ISFINITE(request.height_m)
		&& fabsf(request.height_m - target_height_m) < 0.001f && sticks_centered;

	if (ready) {
		_prepared = true;
		_prepared_at = now;
		publishStatus(uart_altitude_status_s::STATE_PREPARED);

	} else {
		publishStatus(uart_altitude_status_s::STATE_REJECTED);
	}
}

bool FlightTaskAltitudeCruise::update()
{
	_vehicle_status_sub.update();
	const vehicle_status_s &status = _vehicle_status_sub.get();

	_uart_request_sub.update();
	const uart_altitude_request_s &request = _uart_request_sub.get();

	if (request.timestamp != 0 && request.timestamp != _last_request_timestamp) {
		_last_request_timestamp = request.timestamp;
		processRequest(request, status);
	}

	const hrt_abstime now = hrt_absolute_time();

	if (_prepared && !_auto_active && now - _prepared_at > prepare_timeout_us) {
		_prepared = false;
		publishStatus(uart_altitude_status_s::STATE_CANCELLED);
	}

	if (_auto_active && status.arming_state != vehicle_status_s::ARMING_STATE_ARMED) {
		_auto_active = false;
		publishStatus(uart_altitude_status_s::STATE_CANCELLED);
	}

	const bool result = FlightTaskManualAltitudeSmoothVel::update();

	if (_prepared && !_auto_active && status.arming_state == vehicle_status_s::ARMING_STATE_ARMED) {
		// Run the base update (including EKF reset handling) before capturing z.
		// A manual/RC arm must never activate an old UART request.
		if (result && status.latest_arming_reason == vehicle_status_s::ARM_DISARM_REASON_COMMAND_INTERNAL
		    && PX4_ISFINITE(_position(2)) && PX4_ISFINITE(_velocity(2))) {
			_target_z = _position(2) - target_height_m; // local NED: up is negative
			_ramp_z = _position(2);
			_auto_active = true;
			_prepared = false;
			publishStatus(uart_altitude_status_s::STATE_ACTIVE);

		} else {
			_prepared = false;
			publishStatus(uart_altitude_status_s::STATE_REJECTED);
		}
	}

	if (_auto_active && result) {
		_constraints.speed_up = math::min(_constraints.speed_up, climb_speed_m_s);

		if (!_reached_reported
		    && _takeoff_status_sub.get().takeoff_state >= takeoff_status_s::TAKEOFF_STATE_FLIGHT
		    && fabsf(_position(2) - _target_z) < 0.10f
		    && fabsf(_velocity(2)) < 0.15f) {
			_reached_reported = true;
			publishStatus(uart_altitude_status_s::STATE_REACHED);
		}
	}

	return result;
}

void FlightTaskAltitudeCruise::_updateSetpoints()
{
	if (!_auto_active) {
		FlightTaskManualAltitudeSmoothVel::_updateSetpoints();
		return;
	}

	// Only altitude and attitude are controlled. Never invent X/Y position or velocity.
	_position_setpoint.setNaN();
	_velocity_setpoint.setNaN();
	_acceleration_setpoint = matrix::Vector3f(0.f, 0.f, NAN);
	_jerk_setpoint.setNaN();
	_takeoff_status_sub.update();
	const bool ramping = _takeoff_status_sub.get().takeoff_state >= takeoff_status_s::TAKEOFF_STATE_RAMPUP;

	if (ramping) {
		_ramp_z = math::max(_target_z, _ramp_z - climb_speed_m_s * math::min(_deltatime, 0.05f));

	} else {
		// Do not accumulate an altitude error while PX4 is still spooling motors.
		// want_takeoff stays true so PX4 can advance to RAMPUP.
		_ramp_z = _position(2);
	}

	_position_setpoint(2) = _ramp_z;
	_velocity_setpoint(2) = (ramping && _ramp_z > _target_z + 0.02f) ? -climb_speed_m_s : 0.f;
	_yaw_setpoint = NAN; // no absolute heading source is assumed
	_yawspeed_setpoint = 0.f;
}

bool FlightTaskAltitudeCruise::_checkTakeoff()
{
	return _auto_active || FlightTaskManualAltitude::_checkTakeoff();
}

void FlightTaskAltitudeCruise::_ekfResetHandlerPositionZ(float delta_z)
{
	FlightTaskManualAltitudeSmoothVel::_ekfResetHandlerPositionZ(delta_z);

	if (_auto_active && PX4_ISFINITE(delta_z)) {
		_target_z += delta_z;
		_ramp_z += delta_z;
	}
}


void FlightTaskAltitudeCruise::_updateXYSetpoint()
{
	_acceleration_setpoint.xy() =
		_stick_tilt_xy.generateAccelerationSetpointsForAltitudeCruise(
			_sticks.getPitchRoll(), _deltatime, _yaw, _yaw_setpoint);
}
