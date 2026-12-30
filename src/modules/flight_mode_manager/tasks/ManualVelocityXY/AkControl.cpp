// SPDX-License-Identifier: BSD-3-Clause
#include "AkControl.hpp"
#include <drivers/drv_hrt.h>
#include <mathlib/mathlib.h>

using namespace time_literals;

namespace
{
using Status = ak_control_status_s;
constexpr uint64_t StateAge = 1500_ms; // 1 Hz and on change
constexpr uint64_t ManualAge = 400_ms; // unchanged sticks refreshed at 300 ms
constexpr uint64_t ObservationAge = 150_ms;
constexpr uint64_t FusionAge = 400_ms; // EKF delayed horizon
constexpr uint64_t StreamWarmup = 500_ms;
constexpr uint64_t MaxAidGap = 200_ms;
constexpr float SwitchThreshold = 0.5f;
constexpr float MinClearance = 0.10f;

bool recent(uint64_t stamp, uint64_t age)
{
	const uint64_t now = hrt_absolute_time();
	return stamp && stamp <= now && now - stamp < age;
}

template<class T>
uint8_t fusionIssue(const T &aid, uint8_t primary, bool flow)
{
	if (aid.estimator_instance != primary || !recent(aid.timestamp, ObservationAge)
	    || !recent(aid.timestamp_sample, FusionAge)) {
		return flow ? Status::FLOW_STALE : Status::RANGE_STALE;
	}

	if (aid.innovation_rejected) {
		return flow ? Status::FLOW_REJECTED : Status::RANGE_REJECTED;
	}

	if (!aid.fused || !recent(aid.time_last_fuse, FusionAge)) {
		return flow ? Status::FLOW_NOT_FUSED : Status::RANGE_NOT_FUSED;
	}

	return Status::AID_OK;
}
}

void AkControl::report(uint8_t state, uint8_t channel)
{
	const bool fresh = recent(_target.timestamp_sample, _target.TIMEOUT_US) && !_target.timed_out;

	if (_status.state != state || _status.channel != channel || _status.aid_reason != _reason
	    || (channel && (!recent(_status.timestamp, 100_ms) || fresh != _status.target_fresh
			    || _status.target_flags != _target.orgpi_flags))) {
		_status.aid_reason = _reason;
		_status.aid_loss_since = _loss_since;
		_status.recovery_since = _recovery_since;
		_status.target_valid_since = fresh ? _target.valid_since : 0;
		_status.target_flags = _target.orgpi_flags;
		_status.target_fresh = fresh;
		_status.target_valid = fresh && _target.target_valid;
		_status.timestamp = hrt_absolute_time();
		_status.timestamp_sample = _target.timestamp_sample;
		_status.channel = channel;
		_status.state = state;
		_output.publish(_status);
	}
}

void AkControl::beginFirstPosition()
{
	// One opportunity only. All normal flight, pilot and estimator checks still run.
	// The selector counts changes since boot, including initial EKF selection.
	// Snapshot the baseline once. A change from here on still revokes authority.
	estimator_selector_status_s selector{};

	if (_selector.copy(&selector)) {
		_instance_changes = selector.instance_changed_count;
	}

	_permission = Permission::FirstPosition;
	_position_entry = hrt_absolute_time();
}

void AkControl::reset()
{
	_permission = Permission::Locked;
	_position_entry = 0;
	_loss_since = _recovery_since = 0;
	_reason = Status::AID_OK;
	_status.lock_reason = _status.lock_state = 0;
	_last_update = 0;
	report(Status::DISABLED, 0);
}

bool AkControl::airborne()
{
	vehicle_status_s v{};
	vehicle_land_detected_s land{};
	manual_control_switches_s sw{};
	return _vehicle.copy(&v) && recent(v.timestamp, StateAge) && v.arming_state == v.ARMING_STATE_ARMED
	       && v.nav_state == v.NAVIGATION_STATE_POSCTL && v.nav_state_user_intention == v.NAVIGATION_STATE_POSCTL
	       && v.takeoff_time && !v.failsafe && !v.failsafe_and_user_took_over
	       && v.failsafe_defer_state == v.FAILSAFE_DEFER_STATE_DISABLED
	       && _land.copy(&land) && recent(land.timestamp, StateAge) && !land.landed && !land.maybe_landed
	       && !land.ground_contact && !land.freefall
	       && _switches.copy(&sw) && recent(sw.timestamp, StateAge)
	       && sw.arm_switch == sw.SWITCH_POS_ON && sw.kill_switch != sw.SWITCH_POS_ON
	       && sw.termination_switch != sw.SWITCH_POS_ON && sw.return_switch != sw.SWITCH_POS_ON
	       && sw.offboard_switch != sw.SWITCH_POS_ON && sw.loiter_switch != sw.SWITCH_POS_ON;
}

uint8_t AkControl::aiding(bool multi_ekf, const vehicle_local_position_s &pos)
{
	if (!recent(pos.timestamp_sample, ObservationAge)) {
		return Status::LOCAL_STALE;
	}

	if (!pos.xy_valid || !pos.v_xy_valid || !pos.z_valid || !pos.v_z_valid || pos.dead_reckoning) {
		return Status::LOCAL_INVALID;
	}

	if (!pos.dist_bottom_valid || !(pos.dist_bottom_sensor_bitfield & pos.DIST_BOTTOM_SENSOR_RANGE)
	    || !PX4_ISFINITE(pos.dist_bottom) || pos.dist_bottom <= MinClearance) {
		return Status::HEIGHT_INVALID;
	}

	uint8_t primary = 0;

	if (multi_ekf) {
		estimator_selector_status_s sel{};

		if (!_selector.copy(&sel) || !recent(sel.timestamp, StateAge)
		    || sel.primary_instance >= sizeof(sel.healthy) / sizeof(sel.healthy[0])
		    || !sel.healthy[sel.primary_instance] || sel.accel_fault_detected || sel.gyro_fault_detected) {
			return Status::EKF_UNHEALTHY;
		}

		primary = sel.primary_instance;

		if (_instance_changes != sel.instance_changed_count) {
			_instance_changes = sel.instance_changed_count;
			return Status::EKF_CHANGED;
		}
	}

	estimator_aid_source2d_s flow{};
	estimator_aid_source1d_s range{};
	const uint8_t flow_issue = _flow.ChangeInstance(primary) && _flow.copy(&flow)
				   ? fusionIssue(flow, primary, true) : Status::FLOW_STALE;
	const uint8_t range_issue = _range.ChangeInstance(primary) && _range.copy(&range)
				    ? fusionIssue(range, primary, false) : Status::RANGE_STALE;

	if (range_issue != Status::RANGE_STALE && (!PX4_ISFINITE(range.observation) || range.observation <= MinClearance)) {
		return Status::RANGE_INVALID;
	}

	return flow_issue != Status::AID_OK ? flow_issue : range_issue;
}

uint8_t AkControl::evaluate(int channel, int mode_channel, bool multi_ekf, bool centered, bool reset_event,
			    const vehicle_local_position_s &pos)
{
	rc_channels_s radio{};
	manual_control_setpoint_s manual{};

	if (!_radio.copy(&radio) || radio.signal_lost || !recent(radio.timestamp, ObservationAge)
	    || channel > radio.channel_count || !_manual.copy(&manual) || !manual.valid
	    || manual.data_source != manual.SOURCE_RC || !recent(manual.timestamp_sample, ManualAge)) {
		return Status::RC_UNAVAILABLE;
	}

	if (mode_channel == channel) {
		return Status::CHANNEL_CONFLICT;
	}

	for (const auto mapped : radio.function) {
		if (mapped == channel - 1) {
			return Status::CHANNEL_CONFLICT;
		}
	}

	if (!airborne()) {
		return Status::NOT_IN_FLIGHT;
	}

	if (!centered || manual.sticks_moving) {
		return Status::STICK_OVERRIDE;
	}

	if (reset_event || (_last_update && !recent(_last_update, ObservationAge))) {
		return Status::ESTIMATOR_RESET;
	}

	const float sw = radio.channels[channel - 1];

	if (!PX4_ISFINITE(sw)) {
		return Status::RC_UNAVAILABLE;
	}

	_reason = aiding(multi_ekf, pos);
	const uint64_t now = hrt_absolute_time();

	// Only a live request may wait through a fusion gap. Never bypass RC, reset,
	// local navigation, clearance or EKF health checks. Check expiry even on recovery.
	if (_loss_since && now - _loss_since >= MaxAidGap) {
		return Status::POSITION_UNAVAILABLE;
	}

	if (_reason != Status::AID_OK) {
		const bool fusion_gap = _reason >= Status::FLOW_STALE && _reason <= Status::RANGE_NOT_FUSED;
		const bool requested = _permission == Permission::FirstPosition
				       || (_permission == Permission::Requested && _status.channel == channel);

		if (fusion_gap && requested && sw > SwitchThreshold) {
			_permission = Permission::Requested;
			_recovery_since = 0;

			if (!_loss_since) {
				_loss_since = now;
			}

			return Status::AID_PAUSED;
		}

		return Status::POSITION_UNAVAILABLE;
	}

	if (_loss_since) {
		_loss_since = 0;
		_recovery_since = now;
	}

	if (sw < -SwitchThreshold) {
		_permission = Permission::Released;
		return Status::SWITCH_LOW;
	}

	if (sw <= SwitchThreshold) {
		// Allow a sampled intermediate position on the way from OFF to ON.
		// Leaving ON cancels the request even if the pilot stops halfway.
		if (_permission == Permission::Released) {
			return Status::SWITCH_LOW;
		}

		return Status::CYCLE_SWITCH;
	}

	if (_permission == Permission::Locked || (_permission != Permission::FirstPosition && _status.channel != channel)) {
		return Status::CYCLE_SWITCH;
	}

	_permission = Permission::Requested;

	// Do not tie pilot permission to one particular sequence of valid frames.
	// The driver restarts valid_since on withdrawal, invalid flags or timeout.
	if (_recovery_since && now - _recovery_since < StreamWarmup) {
		return Status::RECOVERING;
	}

	if (!_target.target_valid || !_target.alive || _target.timed_out
	    || _target.orgpi_flags != (_target.FLAG_ALIVE | _target.FLAG_CONTROL)
	    || !recent(_target.timestamp_sample, _target.TIMEOUT_US) || !_target.valid_since
	    || _target.valid_since > _target.timestamp_sample || _target.timestamp_sample - _target.valid_since < StreamWarmup
	    || _target.timestamp_sample < _recovery_since || _target.timestamp_sample - _recovery_since < StreamWarmup
	    || _target.timestamp_sample < _position_entry || _target.timestamp_sample - _position_entry < StreamWarmup
	    || !PX4_ISFINITE(_target.vx) || !PX4_ISFINITE(_target.vy) || !PX4_ISFINITE(_target.z)
	    || !PX4_ISFINITE(_target.yaw) || fabsf(_target.yaw) > M_PI_F) {
		return Status::STREAM_UNAVAILABLE;
	}

	_recovery_since = 0;
	return Status::ACTIVE;
}

bool AkControl::update(int channel, int mode_channel, bool multi_ekf, bool centered, bool reset_event,
		       const vehicle_local_position_s &pos)
{
	if (channel <= 0 || channel > 18) {
		reset();
		return false;
	}

	// Keep receiver diagnostics live even when authority is locked.
	if (!_command.copy(&_target)) {
		_target = {};
	}

	_reason = Status::AID_OK;
	const uint8_t state = evaluate(channel, mode_channel, multi_ekf, centered, reset_event, pos);

	if (state == Status::SWITCH_LOW) {
		_status.lock_reason = _status.lock_state = 0;
		_loss_since = _recovery_since = 0;

	} else if (state != Status::STREAM_UNAVAILABLE && state != Status::ACTIVE
		   && state != Status::AID_PAUSED && state != Status::RECOVERING) {
		if (_permission != Permission::Locked) {
			_status.lock_state = state;
			_status.lock_reason = _reason != Status::AID_OK ? _reason : _status.aid_reason;
		}

		_loss_since = _recovery_since = 0;
		_permission = Permission::Locked;
	}

	_last_update = hrt_absolute_time();
	report(state, channel);
	return active();
}
