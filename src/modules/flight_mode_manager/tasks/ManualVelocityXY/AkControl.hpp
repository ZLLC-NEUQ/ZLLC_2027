// SPDX-License-Identifier: BSD-3-Clause
#pragma once

#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/ak_motion_target.h>
#include <uORB/topics/ak_control_status.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/estimator_aid_source1d.h>
#include <uORB/topics/estimator_aid_source2d.h>
#include <uORB/topics/estimator_selector_status.h>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/manual_control_switches.h>
#include <uORB/topics/rc_channels.h>
#include <uORB/topics/vehicle_status.h>
#include <uORB/topics/vehicle_land_detected.h>

// Owns permission only for the lifetime of a normal Position task. Never changes mode.
class AkControl
{
public:
	~AkControl() { reset(); }
	void reset();
	void beginFirstPosition();
	bool active() const { return _status.state == ak_control_status_s::ACTIVE; }
	const ak_motion_target_s &target() const { return _target; }
	bool update(int channel, int mode_channel, bool multi_ekf, bool centered, bool reset_event,
		    const vehicle_local_position_s &pos);

private:
	uint8_t evaluate(int channel, int mode_channel, bool multi_ekf, bool centered, bool reset_event,
			 const vehicle_local_position_s &pos);
	bool airborne();
	uint8_t aiding(bool multi_ekf, const vehicle_local_position_s &pos);
	void report(uint8_t state, uint8_t channel);

	uORB::Subscription _command{ORB_ID(ak_motion_target)};
	uORB::Subscription _radio{ORB_ID(rc_channels)};
	uORB::Subscription _manual{ORB_ID(manual_control_setpoint)};
	uORB::Subscription _switches{ORB_ID(manual_control_switches)};
	uORB::Subscription _vehicle{ORB_ID(vehicle_status)};
	uORB::Subscription _land{ORB_ID(vehicle_land_detected)};
	uORB::Subscription _selector{ORB_ID(estimator_selector_status)};
	uORB::Subscription _flow{ORB_ID(estimator_aid_src_optical_flow)};
	uORB::Subscription _range{ORB_ID(estimator_aid_src_rng_hgt)};
	uORB::Publication<ak_control_status_s> _output{ORB_ID(ak_control_status)};
	ak_control_status_s _status{};
	ak_motion_target_s _target{};
	// Only an existing request can survive a brief fusion interruption.
	enum class Permission : uint8_t { Locked, FirstPosition, Released, Requested };
	Permission _permission{Permission::Locked};
	uint64_t _loss_since{};
	uint64_t _recovery_since{};
	uint8_t _reason{};
	uint64_t _position_entry{};
	uint64_t _last_update{};
	uint32_t _instance_changes{};
};
