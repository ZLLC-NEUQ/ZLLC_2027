// SPDX-License-Identifier: BSD-3-Clause
#include "AkProtocol.hpp"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/Serial.hpp>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/ak_motion_target.h>
#include <uORB/topics/vehicle_attitude.h>
#include <uORB/topics/vehicle_local_position.h>

#include <cerrno>
#include <pthread.h>

static_assert(ak_motion_target_s::FLAG_ALIVE == ak_protocol::flag_alive
	      &&ak_motion_target_s::FLAG_CONTROL == ak_protocol::flag_control, "AK flag mismatch");

// UART1 is a transport only. This module never changes flight mode or publishes flight setpoints.
class UartAk : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;

	explicit UartAk(const char *port) :
		ScheduledWorkItem(MODULE_NAME, px4::serial_port_to_wq(port)),
		_serial(port, baudrate, ByteSize::EightBits, Parity::None, StopBits::One, FlowControl::Disabled)
	{}

	~UartAk() override
	{
		pthread_mutex_destroy(&_status_mutex);
	}

	static int task_spawn(int argc, char *argv[])
	{
#if defined(__PX4_POSIX)

		// A test instance must explicitly name its virtual UART.
		if (argc != 3 || strcmp(argv[1], "-d") != 0 || !argv[2][0]) {
			return print_usage("supply -d <device>");
		}

		const char *port = argv[2];
#else
		const char *port = CONFIG_BOARD_SERIAL_TEL1;
#endif
		auto *instance = new UartAk(port);

		if (!instance) {
			PX4_ERR("allocation failed");
			return PX4_ERROR;
		}

		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;
		instance->ScheduleOnInterval(period_us);
		return PX4_OK;
	}

	static int custom_command(int argc, char *argv[])
	{
		return print_usage("unknown command");
	}

	static int print_usage(const char *reason = nullptr)
	{
		if (reason) {
			PX4_WARN("%s", reason);
		}

		PRINT_MODULE_DESCRIPTION("Send AK NED state frames and receive companion intent without granting control.");
		PRINT_MODULE_USAGE_NAME("uart_ak", "driver");
		PRINT_MODULE_USAGE_COMMAND("start");
#if defined(__PX4_POSIX)
		PRINT_MODULE_USAGE_PARAM_STRING('d', nullptr, "<device>", "Virtual UART", false);
#endif
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return PX4_OK;
	}

	int print_status() override
	{
		pthread_mutex_lock(&_status_mutex);
		const LinkStatus s = _status;
		pthread_mutex_unlock(&_status_mutex);

		const float rate = s.last_tx > s.first_tx ? static_cast<float>(s.frames - 1) * 1e6f /
				   static_cast<float>(s.last_tx - s.first_tx) : 0.f;
		PX4_INFO("%s %u 8N1, AK TX 29 B / RX 15 B, NED", _serial.getPort(), (unsigned)baudrate);
		PX4_INFO("State TX: %u frames, %.1f Hz, %u skipped, last attitude skew %u us",
			 (unsigned)s.frames, (double)rate, (unsigned)s.skipped, (unsigned)s.skew_us);
		PX4_INFO("Last state: v_xy_valid=%d v_z_valid=%d z_valid=%d heading_good=%d",
			 s.vxy_valid, s.vz_valid, s.z_valid, s.heading_good);
		PX4_INFO("Command RX: %u frames, %u CRC errors, %u rejected, %u timeouts, %u publish failures",
			 (unsigned)s.received, (unsigned)s.crc_failures, (unsigned)s.rejected, (unsigned)s.timeouts,
			 (unsigned)s.publish_errors);

		if (s.received) {
			const auto &m = s.target;
			const hrt_abstime age = hrt_elapsed_time(&m.timestamp_sample);
			const bool expired = m.timed_out || age >= ak_motion_target_s::TIMEOUT_US;
			PX4_INFO("orgpi_flags=0x%02x age=%u ms alive=%d target_valid=%d timed_out=%d",
				 (unsigned)m.orgpi_flags, (unsigned)(age / 1000), !expired && m.alive,
				 !expired && m.target_valid, expired);

			if (!expired && m.target_valid) {
				PX4_INFO("Companion intent: vx=%.3f vy=%.3f m/s z=%.3f m yaw=%.4f rad omega=%.4f rad/s",
					 (double)m.vx, (double)m.vy, (double)m.z, (double)m.yaw, (double)m.omega);
			}
		}

		return PX4_OK;
	}

private:
	static constexpr uint32_t baudrate = 115200;
	static constexpr hrt_abstime period_us = 10000;
	static constexpr hrt_abstime max_sample_age_us = 100000;
	static constexpr hrt_abstime max_skew_us = 20000;

	struct LinkStatus {
		ak_motion_target_s target{};
		hrt_abstime first_tx{};
		hrt_abstime last_tx{};
		uint32_t frames{};
		uint32_t skipped{};
		uint32_t skew_us{};
		uint32_t received{};
		uint32_t crc_failures{};
		uint32_t rejected{};
		uint32_t timeouts{};
		uint32_t publish_errors{};
		bool vxy_valid{};
		bool vz_valid{};
		bool z_valid{};
		bool heading_good{};
	};

	void Run() override
	{
		// Keep UART operations in one NuttX task group.
		if (should_exit() || (!_serial.isOpen() && !_serial.open()) || !receive_command() || !send_state()) {
			ScheduleClear();

			if (_last_rx) {
				publish_target(ak_protocol::Command{}, true);
			}

			_serial.close();
			exit_and_cleanup(desc);
		}
	}

	void publish_target(const ak_protocol::Command &cmd, bool expired)
	{
		if (expired || !cmd.target_valid) {
			_valid_since = 0;
		}

		ak_motion_target_s msg{};
		msg.timestamp = hrt_absolute_time();
		msg.timestamp_sample = _last_rx;
		msg.valid_since = _valid_since;
		msg.orgpi_flags = _last_flags;
		msg.timed_out = expired;
		msg.alive = !expired && cmd.alive();
		msg.target_valid = !expired && cmd.target_valid;
		msg.vx = msg.target_valid ? cmd.vx : NAN;
		msg.vy = msg.target_valid ? cmd.vy : NAN;
		msg.z = msg.target_valid ? cmd.z : NAN;
		msg.yaw = msg.target_valid ? cmd.yaw : NAN;
		msg.omega = msg.target_valid ? cmd.omega : NAN;
		const bool sent = _target_pub.publish(msg);
		pthread_mutex_lock(&_status_mutex);
		_status.target = msg;
		_status.publish_errors += !sent;
		_status.timeouts += expired;
		pthread_mutex_unlock(&_status_mutex);

		if (expired) {
			_last_rx = 0;
		}
	}

	bool receive_command()
	{
		const hrt_abstime now = hrt_absolute_time();

		if (_last_rx && now - _last_rx >= ak_motion_target_s::TIMEOUT_US) {
			publish_target(ak_protocol::Command{}, true);
		}

		uint8_t bytes[256];
		const ssize_t count = _serial.read(bytes, sizeof(bytes));

		if (count < 0 && errno != EAGAIN && errno != EINTR) {
			PX4_ERR("UART read failed: %d", errno);
			return false;
		}

		if (count <= 0) {
			return true;
		}

		if (_last_byte && now - _last_byte >= ak_motion_target_s::TIMEOUT_US) {
			_parser.reset();
		}

		_last_byte = now;
		ak_protocol::Command cmd{};
		uint32_t received = 0;
		uint32_t rejected = 0;

		for (ssize_t i = 0; i < count; ++i) {
			if (_parser.feed(bytes[i], cmd)) {
				++received;

				// Preserve a withdrawal even if another valid frame follows in the same read.
				if (!cmd.target_valid) {
					_valid_since = 0;

				} else if (!_valid_since) {
					_valid_since = now;
				}


				if (cmd.orgpi_flags != 0 && cmd.orgpi_flags != ak_protocol::flag_alive && !cmd.target_valid) {
					++rejected;
				}
			}
		}

		// A burst of complete frames replaces the target once, using the last CRC-valid declaration.
		if (received) {
			_last_rx = now;
			_last_flags = cmd.orgpi_flags;
			publish_target(cmd, false);
		}

		pthread_mutex_lock(&_status_mutex);
		_status.crc_failures = _parser.crc_failures();
		_status.received += received;
		_status.rejected += rejected;
		pthread_mutex_unlock(&_status_mutex);
		return true;
	}

	static hrt_abstime difference(hrt_abstime a, hrt_abstime b)
	{
		return a >= b ? a - b : b - a;
	}

	bool prepare_state()
	{
		vehicle_local_position_s pos{};

		if (!_position_sub.update(&pos)) {
			return false;
		}

		vehicle_attitude_s current{};
		_attitude_sub.copy(&current);
		const hrt_abstime sample = pos.timestamp_sample;
		const hrt_abstime now = hrt_absolute_time();
		const bool use_previous = _previous.timestamp_sample
					  && difference(sample, _previous.timestamp_sample) < difference(sample, current.timestamp_sample);
		const vehicle_attitude_s attitude = use_previous ? _previous : current;
		_previous = current;
		const hrt_abstime skew = difference(sample, attitude.timestamp_sample);

		// Ground estimates may lack horizontal aiding. Transmit finite values, not validity bits.
		if (!sample || sample <= _last_sample || sample > now || now - sample > max_sample_age_us
		    || !attitude.timestamp_sample || attitude.timestamp_sample > now
		    || now - attitude.timestamp_sample > max_sample_age_us || skew > max_skew_us
		    || !ak_protocol::encode_state(_frame, sample, pos.vx, pos.vy, pos.vz, pos.z, attitude.q)) {
			pthread_mutex_lock(&_status_mutex);
			++_status.skipped;
			pthread_mutex_unlock(&_status_mutex);
			return false;
		}

		_last_sample = sample;
		_tx_offset = 0;
		pthread_mutex_lock(&_status_mutex);
		_status.skew_us = skew;
		_status.vxy_valid = pos.v_xy_valid;
		_status.vz_valid = pos.v_z_valid;
		_status.z_valid = pos.z_valid;
		_status.heading_good = pos.heading_good_for_control;
		pthread_mutex_unlock(&_status_mutex);
		return true;
	}

	bool send_state()
	{
		if (_tx_offset == sizeof(_frame) && !prepare_state()) {
			return true;
		}

		// Preserve the remainder of a partially written frame across work queue iterations.
		const ssize_t written = _serial.write(_frame + _tx_offset, sizeof(_frame) - _tx_offset);

		if (written < 0 && errno != EAGAIN && errno != EINTR) {
			PX4_ERR("UART write failed: %d", errno);
			return false;
		}

		if (written <= 0) {
			if (_tx_offset == 0) {
				_tx_offset = sizeof(_frame);
			}

			return true;
		}

		_tx_offset += static_cast<size_t>(written);

		if (_tx_offset == sizeof(_frame)) {
			const hrt_abstime now = hrt_absolute_time();
			pthread_mutex_lock(&_status_mutex);

			if (_status.frames == 0) {
				_status.first_tx = now;
			}

			_status.last_tx = now;
			++_status.frames;
			pthread_mutex_unlock(&_status_mutex);
		}

		return true;
	}

	device::Serial _serial;
	uORB::Subscription _position_sub{ORB_ID(vehicle_local_position)};
	uORB::Subscription _attitude_sub{ORB_ID(vehicle_attitude)};
	uORB::Publication<ak_motion_target_s> _target_pub{ORB_ID(ak_motion_target)};
	vehicle_attitude_s _previous{};
	ak_protocol::CommandParser _parser;
	hrt_abstime _last_rx{};
	hrt_abstime _valid_since{};
	hrt_abstime _last_byte{};
	hrt_abstime _last_sample{};
	uint8_t _last_flags{};
	uint8_t _frame[ak_protocol::state_packet_size] {};
	size_t _tx_offset{sizeof(_frame)};
	pthread_mutex_t _status_mutex = PTHREAD_MUTEX_INITIALIZER;
	LinkStatus _status{};
};

ModuleBase::Descriptor UartAk::desc{UartAk::task_spawn, UartAk::custom_command, UartAk::print_usage};

extern "C" __EXPORT int uart_ak_main(int argc, char *argv[])
{
	return ModuleBase::main(UartAk::desc, argc, argv);
}
