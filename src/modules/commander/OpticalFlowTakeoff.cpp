// SPDX-License-Identifier: BSD-3-Clause
#include "OpticalFlowTakeoff.hpp"
#include "UserModeIntention.hpp"

#include <lib/parameters/param.h>
#include <math.h>
#include <stdio.h>

using namespace time_literals;

namespace
{
// Land detection, RC switches and the EKF selector publish at 1 Hz or on change.
constexpr hrt_abstime StateMaxAge = 1500_ms;
constexpr hrt_abstime ObservationMaxAge = 150_ms;
constexpr hrt_abstime RcMaxAge = 400_ms; // Unchanged RC inputs are refreshed every 300 ms.
constexpr hrt_abstime FusionMaxAge = 400_ms; // Includes the EKF delayed fusion horizon.
constexpr hrt_abstime StableTime = 1_s;
constexpr hrt_abstime TakeoffWindow = 10_s;
constexpr float StickLimit = 0.10f;
constexpr float MinClearance = 0.10f;
constexpr int32_t AltitudeSlotValue = 1; // COM_FLTMODEn values, distinct from nav_state.
constexpr int32_t PositionSlotValue = 2;

bool slotAssigned(int32_t slot, int32_t expected)
{
	if (slot < 1 || slot > manual_control_switches_s::MODE_SLOT_NUM) {
		return false;
	}

	char name[sizeof("COM_FLTMODE6")];
	snprintf(name, sizeof(name), "COM_FLTMODE%u", (unsigned)slot);
	int32_t mode = -1;
	return param_get(param_find(name), &mode) == 0 && mode == expected;
}

constexpr float MaxSpeed = 0.5f; // Avoid changing stick response during a manoeuvre.

bool fresh(hrt_abstime stamp, hrt_abstime limit)
{
	const hrt_abstime now = hrt_absolute_time();
	return stamp != 0 && stamp <= now && now - stamp <= limit;
}

template<typename T>
bool recentlyFused(const T &aid, uint8_t primary, hrt_abstime takeoff_time)
{
	return aid.estimator_instance == primary && aid.fused && !aid.innovation_rejected
	       && fresh(aid.timestamp, ObservationMaxAge) && fresh(aid.time_last_fuse, FusionMaxAge)
	       && fresh(aid.timestamp_sample, FusionMaxAge) && aid.time_last_fuse >= takeoff_time
	       && aid.timestamp_sample >= takeoff_time;
}
}

void OpticalFlowTakeoff::rememberPositionSlot(uint32_t request_count)
{
	_selected = true;
	_rc_request = request_count;
}

bool OpticalFlowTakeoff::prepareGroundMode(int32_t slot, const vehicle_status_s &status,
		const vehicle_land_detected_s &land, UserModeIntention &intention, bool allowed)
{
	constexpr uint8_t position = vehicle_status_s::NAVIGATION_STATE_POSCTL;
	constexpr uint8_t altitude = vehicle_status_s::NAVIGATION_STATE_ALTCTL;

	if (!ownsSelection(intention.requestCount()) || status.arming_state != status.ARMING_STATE_DISARMED
	    || (intention.get() != position && intention.get() != altitude)) {
		return false;
	}

	// The initial RC selection can arrive before the first landed or manual-control sample.
	// Re-evaluate while disarmed. Revert a temporary substitution if the option is disabled.
	bool centered = false;
	const bool stage = allowed && !status.is_vtol && status.vehicle_type == status.VEHICLE_TYPE_ROTARY_WING
			   && !status.rc_calibration_in_progress && !status.takeoff_time && land.landed
			   && fresh(land.timestamp, StateMaxAge) && slotAssigned(slot, PositionSlotValue)
			   && pilotInControl(slot, false, centered);
	const uint8_t target = stage ? altitude : position;

	if (target != intention.get() && intention.change(target, ModeChangeSource::OpticalFlowTakeoff)) {
		rememberPositionSlot(intention.requestCount());
		return stage;
	}

	return false;
}

void OpticalFlowTakeoff::onArm(int32_t slot, const vehicle_status_s &status, const vehicle_land_detected_s &land,
			       bool from_position)
{
	cancel();

	if (slot < 1 || slot > manual_control_switches_s::MODE_SLOT_NUM || !land.landed || !fresh(land.timestamp, StateMaxAge)
	    || status.arming_state != status.ARMING_STATE_ARMED || status.takeoff_time != 0
	    || status.vehicle_type != vehicle_status_s::VEHICLE_TYPE_ROTARY_WING || status.is_vtol
	    || status.nav_state != vehicle_status_s::NAVIGATION_STATE_ALTCTL
	    || status.nav_state_user_intention != vehicle_status_s::NAVIGATION_STATE_ALTCTL
	    || (status.latest_arming_reason != vehicle_status_s::ARM_DISARM_REASON_RC_SWITCH
		&& status.latest_arming_reason != vehicle_status_s::ARM_DISARM_REASON_RC_BUTTON
		&& status.latest_arming_reason != vehicle_status_s::ARM_DISARM_REASON_STICK_GESTURE)) {
		return;
	}

	// A slot is not an RC channel. Reject a stale configuration after remapping the mode switch.
	manual_control_switches_s sw{};

	if (_switches.copy(&sw) && fresh(sw.timestamp, StateMaxAge) && sw.mode_slot == slot
	    && slotAssigned(slot, from_position ? PositionSlotValue : AltitudeSlotValue)) {
		_slot = slot;
		_stable_since = 0;
		_last_check = 0;
	}
}

bool OpticalFlowTakeoff::pilotInControl(uint8_t slot, bool require_arm_switch, bool &centered)
{
	manual_control_setpoint_s rc{};
	manual_control_switches_s sw{};

	if (!_manual.copy(&rc) || !rc.valid || rc.data_source != manual_control_setpoint_s::SOURCE_RC
	    || !fresh(rc.timestamp_sample, RcMaxAge) || !fresh(rc.timestamp, RcMaxAge)
	    || !_switches.copy(&sw) || !fresh(sw.timestamp, StateMaxAge) || sw.mode_slot != slot
	    || (require_arm_switch && sw.arm_switch != sw.SWITCH_POS_ON)
	    || sw.return_switch == sw.SWITCH_POS_ON || sw.loiter_switch == sw.SWITCH_POS_ON
	    || sw.offboard_switch == sw.SWITCH_POS_ON || sw.kill_switch == sw.SWITCH_POS_ON
	    || sw.termination_switch == sw.SWITCH_POS_ON) {
		return false;
	}

	centered = fabsf(rc.roll) <= StickLimit && fabsf(rc.pitch) <= StickLimit
		   && fabsf(rc.yaw) <= StickLimit && fabsf(rc.throttle) <= StickLimit;
	return true;
}

bool OpticalFlowTakeoff::positioningReady(bool multi_ekf, hrt_abstime takeoff_time)
{
	uint8_t primary = 0;

	if (multi_ekf) {
		estimator_selector_status_s selector{};

		if (!_selector.copy(&selector) || !fresh(selector.timestamp, StateMaxAge)
		    || selector.primary_instance >= sizeof(selector.healthy) / sizeof(selector.healthy[0])
		    || !selector.healthy[selector.primary_instance] || selector.accel_fault_detected || selector.gyro_fault_detected) {
			return false;
		}

		primary = selector.primary_instance;

		if (_selector_changes != selector.instance_changed_count || _flow_aid.get_instance() != primary) {
			_selector_changes = selector.instance_changed_count;
			_stable_since = 0;
		}
	}

	vehicle_local_position_s pos{};

	if (!_position.copy(&pos) || !fresh(pos.timestamp, ObservationMaxAge) || !fresh(pos.timestamp_sample, ObservationMaxAge)
	    || !pos.xy_valid || !pos.v_xy_valid || !pos.z_valid || !pos.v_z_valid || pos.dead_reckoning
	    || !PX4_ISFINITE(pos.x) || !PX4_ISFINITE(pos.y) || !PX4_ISFINITE(pos.z) || !PX4_ISFINITE(pos.heading)
	    || !pos.dist_bottom_valid || !(pos.dist_bottom_sensor_bitfield & pos.DIST_BOTTOM_SENSOR_RANGE)
	    || !(pos.dist_bottom > MinClearance) || !PX4_ISFINITE(pos.dist_bottom)
	    || !(pos.vx * pos.vx + pos.vy * pos.vy <= MaxSpeed * MaxSpeed) || !(fabsf(pos.vz) <= MaxSpeed)) {
		return false;
	}

	if (pos.xy_reset_counter != _xy_resets || pos.vxy_reset_counter != _velocity_resets
	    || pos.heading_reset_counter != _heading_resets || pos.dist_bottom_reset_counter != _height_resets) {
		_height_resets = pos.dist_bottom_reset_counter;
		_xy_resets = pos.xy_reset_counter;
		_velocity_resets = pos.vxy_reset_counter;
		_heading_resets = pos.heading_reset_counter;
		_stable_since = 0;
	}

	// Aiding flags can stay set after data stops. Require both live input and actual, recent fusion.
	vehicle_optical_flow_s flow{};
	estimator_aid_source2d_s flow_aid{};
	estimator_aid_source1d_s range_aid{};
	return _flow.copy(&flow) && fresh(flow.timestamp_sample, ObservationMaxAge) && fresh(flow.timestamp, ObservationMaxAge)
	       && flow.quality > 0 && flow.integration_timespan_us > 0
	       && PX4_ISFINITE(flow.pixel_flow[0]) && PX4_ISFINITE(flow.pixel_flow[1])
	       && flow.distance_m > MinClearance && flow.distance_m >= flow.min_ground_distance
	       && flow.distance_m <= flow.max_ground_distance && PX4_ISFINITE(flow.distance_m)
	       && _flow_aid.ChangeInstance(primary) && _range_aid.ChangeInstance(primary)
	       && _flow_aid.copy(&flow_aid) && recentlyFused(flow_aid, primary, takeoff_time)
	       && _range_aid.copy(&range_aid) && recentlyFused(range_aid, primary, takeoff_time)
	       && range_aid.observation > MinClearance && PX4_ISFINITE(range_aid.observation);
}

OpticalFlowTakeoff::Result OpticalFlowTakeoff::update(const vehicle_status_s &status, const vehicle_land_detected_s &land,
		const failsafe_flags_s &flags, bool can_run_position, bool multi_ekf)
{
	bool centered = false;

	if (!active() || status.arming_state != vehicle_status_s::ARMING_STATE_ARMED
	    || status.nav_state != vehicle_status_s::NAVIGATION_STATE_ALTCTL
	    || status.nav_state_user_intention != vehicle_status_s::NAVIGATION_STATE_ALTCTL
	    || status.failsafe || status.failsafe_and_user_took_over || status.failsafe_defer_state != status.FAILSAFE_DEFER_STATE_DISABLED
	    || flags.manual_control_signal_lost || !pilotInControl(_slot, status.latest_arming_reason == status.ARM_DISARM_REASON_RC_SWITCH, centered)
	    || !fresh(land.timestamp, StateMaxAge) || land.freefall || (status.takeoff_time && land.landed)) {
		cancel();
		return Result::Cancelled;
	}

	if (!status.takeoff_time) {
		return Result::Waiting;
	}

	if (!fresh(status.takeoff_time, TakeoffWindow)) {
		cancel();
		return Result::TimedOut;
	}

	const bool ready = centered && can_run_position && !land.ground_contact && !land.maybe_landed && !land.in_descend
			   && !flags.local_position_invalid && !flags.local_position_invalid_relaxed
			   && !flags.local_altitude_invalid && !flags.local_velocity_invalid
			   && positioningReady(multi_ekf, status.takeoff_time);
	const hrt_abstime now = hrt_absolute_time();

	if (!ready) {
		_stable_since = 0;

	} else if (!_stable_since || now - _last_check > ObservationMaxAge) {
		_stable_since = now;

	} else if (now - _stable_since >= StableTime) {
		cancel(); // Consume the opportunity even if Commander declines the transition.
		return Result::RequestPosition;
	}

	_last_check = now;
	return Result::Waiting;
}
