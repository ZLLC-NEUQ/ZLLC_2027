// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <drivers/drv_hrt.h>
#include <uORB/Subscription.hpp>
#include <uORB/topics/estimator_selector_status.h>
#include <uORB/topics/estimator_aid_source1d.h>
#include <uORB/topics/estimator_aid_source2d.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/manual_control_switches.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_optical_flow.h>
#include <uORB/topics/failsafe_flags.h>
#include <uORB/topics/vehicle_land_detected.h>
#include <uORB/topics/vehicle_status.h>

class UserModeIntention;

/** One opportunity per manual ground arming. Never arms or generates setpoints. */
class OpticalFlowTakeoff
{
public:
	enum class Result { Waiting, Cancelled, TimedOut, RequestPosition };

	// Track only a physical RC Position selection, never a boot default, GCS or mode executor.
	void rememberPositionSlot(uint32_t request_count);
	bool ownsSelection(uint32_t request_count) const { return _selected && _rc_request == request_count; }
	bool prepareGroundMode(int32_t slot, const vehicle_status_s &status, const vehicle_land_detected_s &land,
			       UserModeIntention &intention, bool allowed);
	void onArm(int32_t slot, const vehicle_status_s &status, const vehicle_land_detected_s &land,
		   bool from_position = false);
	uint8_t slot() const { return _slot; }
	bool active() const { return _slot != 0; }
	void cancel() { _slot = 0; }

	Result update(const vehicle_status_s &status, const vehicle_land_detected_s &land, const failsafe_flags_s &flags,
		      bool can_run_position, bool multi_ekf);

private:
	bool pilotInControl(uint8_t slot, bool require_arm_switch, bool &centered);
	bool _selected{false};
	uint32_t _rc_request{};
	bool positioningReady(bool multi_ekf, hrt_abstime takeoff_time);

	// Independent subscriptions never consume Commander's RC updates.
	uORB::Subscription _switches{ORB_ID(manual_control_switches)};
	uORB::Subscription _manual{ORB_ID(manual_control_setpoint)};
	uORB::Subscription _position{ORB_ID(vehicle_local_position)};
	uORB::Subscription _flow{ORB_ID(vehicle_optical_flow)};
	uORB::Subscription _selector{ORB_ID(estimator_selector_status)};
	uORB::Subscription _flow_aid{ORB_ID(estimator_aid_src_optical_flow)};
	uORB::Subscription _range_aid{ORB_ID(estimator_aid_src_rng_hgt)};

	hrt_abstime _stable_since{};
	hrt_abstime _last_check{};
	uint32_t _selector_changes{};
	uint8_t _xy_resets{};
	uint8_t _velocity_resets{};
	uint8_t _heading_resets{};
	uint8_t _height_resets{};
	uint8_t _slot{};
};
