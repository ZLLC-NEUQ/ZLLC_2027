#pragma once

#include "FlightTaskManualAltitudeSmoothVel.hpp"
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/uart_altitude_request.h>
#include <uORB/topics/uart_altitude_status.h>
#include <uORB/topics/takeoff_status.h>
#include <uORB/topics/vehicle_status.h>

class FlightTaskAltitudeCruise : public FlightTaskManualAltitudeSmoothVel
{
public:
	FlightTaskAltitudeCruise();
	virtual ~FlightTaskAltitudeCruise() = default;

	bool activate(const trajectory_setpoint_s &last_setpoint) override;
	void reActivate() override;
	bool updateInitialize() override;
	bool update() override;

protected:
	void _updateSetpoints() override;
	void _updateXYSetpoint() override;
	bool _checkTakeoff() override;
	void _ekfResetHandlerPositionZ(float delta_z) override;

private:
	void processRequest(const uart_altitude_request_s &request, const vehicle_status_s &status);
	void publishStatus(uint8_t state);

	static constexpr float target_height_m = 0.7f;
	static constexpr float climb_speed_m_s = 0.25f;
	static constexpr hrt_abstime prepare_timeout_us = 3000000;
	uORB::SubscriptionData<uart_altitude_request_s> _uart_request_sub{ORB_ID(uart_altitude_request)};
	uORB::SubscriptionData<takeoff_status_s> _takeoff_status_sub{ORB_ID(takeoff_status)};
	uORB::SubscriptionData<vehicle_status_s> _vehicle_status_sub{ORB_ID(vehicle_status)};
	uORB::Publication<uart_altitude_status_s> _uart_status_pub{ORB_ID(uart_altitude_status)};
	uint32_t _request_id{0};
	hrt_abstime _last_request_timestamp{0};
	hrt_abstime _prepared_at{0};
	float _target_z{NAN};
	float _ramp_z{NAN};
	bool _prepared{false};
	bool _auto_active{false};
	bool _reached_reported{false};
};
