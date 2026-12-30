#include "MicoLink.hpp"
#include "MspSensorPair.hpp"
#include "MspAiding.hpp"

#include <drivers/drv_sensor.h>
#include <lib/drivers/device/Device.hpp>
#include <lib/parameters/param.h>
#include <uORB/PublicationMulti.hpp>

#include <drivers/drv_hrt.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/events.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/Serial.hpp>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Publication.hpp>
#include <uORB/topics/mtf02p.h>
#include <cerrno>
#include <pthread.h>

class Mtf02p : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;

	explicit Mtf02p(const char *port) :
		ScheduledWorkItem(MODULE_NAME, px4::serial_port_to_wq(port)),
		_serial(port, 115200, ByteSize::EightBits, Parity::None, StopBits::One, FlowControl::Disabled)
	{
		int32_t mode = 0;
		float scale = 0.f;
		param_get(param_find("MTF02P_AID"), &mode);
		param_get(param_find("MTF_RAD_CNT"), &scale);

		device::Device::DeviceId id{};
		id.devid_s.bus_type = device::Device::DeviceBusType_SERIAL;
		const size_t len = strlen(port);

		if (len && port[len - 1] >= '0' && port[len - 1] <= '9') {
			id.devid_s.bus = port[len - 1] - '0';
		}

		id.devid_s.devtype = DRV_DIST_DEVTYPE_MTF02P;
		const uint32_t range_id = id.devid;
		id.devid_s.devtype = DRV_FLOW_DEVTYPE_MTF02P;
		_aiding.configure(mode, scale, range_id, id.devid);

		if (_aiding.mode() != MspAiding::Disabled) {
			_range_pub.advertise();
		}

		if (_aiding.mode() == MspAiding::RangeAndFlow) {
			_flow_pub.advertise();
		}
	}

	~Mtf02p() override
	{
		pthread_mutex_destroy(&_mutex);
	}

	static int task_spawn(int argc, char *argv[])
	{
		int index = 1;
		const char *port = nullptr;

		if (px4_getopt(argc, argv, "d:", &index, &port) != 'd' || !port || index != argc) {
			print_usage("specify UART with -d");
			return PX4_ERROR;
		}

		auto *instance = new Mtf02p(port);

		if (!instance) {
			return PX4_ERROR;
		}

		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;
		instance->ScheduleOnInterval(5000); // Poll four times per nominal 50 Hz report.
		return PX4_OK;
	}

	static int custom_command(int, char *[])
	{
		return print_usage("unknown command");
	}

	static int print_usage(const char *reason = nullptr)
	{
		if (reason) {
			PX4_WARN("%s", reason);
		}

		PRINT_MODULE_DESCRIPTION("Receive MTF-02P MicoLink or MSPv2 reports on the mtf02p topic.");
		PRINT_MODULE_USAGE_NAME("mtf02p", "driver");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_PARAM_STRING('d', nullptr, "<device>", "UART device", false);
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return PX4_OK;
	}

	int print_status() override
	{
		pthread_mutex_lock(&_mutex);
		const Status s = _status;
		pthread_mutex_unlock(&_mutex);
		PX4_INFO("%s 115200 8N1: %u bytes, %u reports, %u checksum errors",
			 _serial.getPort(), (unsigned)s.bytes, (unsigned)s.reports, (unsigned)s.errors);

		PX4_INFO("MSP aiding %d, %.6f rad/count, range %u, flow %u published",
			 (int)_aiding.mode(), (double)_aiding.rad_count(), (unsigned)s.ranges, (unsigned)s.flows);

		if (s.publish_errors) {
			PX4_WARN("%u uORB publish failures", (unsigned)s.publish_errors);
		}

		const auto &m = s.last;

		if (m.timestamp_sample) {
			PX4_INFO("%s: age %u ms, range %u mm, flow quality %u",
				 m.protocol == mtf02p_s::PROTOCOL_MSP ? "MSPv2" : "MicoLink",
				 (unsigned)(hrt_elapsed_time(&m.timestamp_sample) / 1000),
				 (unsigned)m.distance_mm, m.flow_quality);

			if (m.protocol == mtf02p_s::PROTOCOL_MSP) {
				PX4_INFO("Raw motion X/Y %ld %ld, range quality %u",
					 (long)m.msp_motion_x, (long)m.msp_motion_y, m.msp_range_quality);

			} else {
				PX4_INFO("Flow X/Y %d %d cm/s at 1 m, seq %u, ToF/flow status %u/%u",
					 m.flow_vel_x, m.flow_vel_y, m.sequence, m.tof_status, m.flow_status);
			}

		} else {
			PX4_INFO("Waiting for MicoLink 0x51 or MSPv2 flow + range");
		}

		if (s.bytes && (!m.timestamp_sample || hrt_elapsed_time(&m.timestamp_sample) > 500000)) {
			// Show a bounded snapshot only on request, without a second UART reader.
			const unsigned count = s.bytes < sizeof(s.raw) ? s.bytes : sizeof(s.raw);
			char line[16 * 3 + 1] {};

			for (unsigned i = 0; i < count; ++i) {
				const unsigned idx = (s.bytes - count + i) % sizeof(s.raw);
				const unsigned offset = (i % 16) * 3;
				snprintf(line + offset, sizeof(line) - offset, "%02x ", s.raw[idx]);

				if (i % 16 == 15 || i + 1 == count) {
					PX4_INFO("RX: %s", line);
				}
			}
		}

		return PX4_OK;
	}

private:
	struct Status {
		mtf02p_s last{};
		uint32_t bytes{};
		uint32_t reports{};
		uint32_t errors{};
		uint32_t publish_errors{};
		uint32_t ranges{};
		uint32_t flows{};
		uint8_t raw[64] {};
	};

	void Run() override
	{
		// Keep the file descriptor in the same NuttX task group throughout.
		if (should_exit() || (!_serial.isOpen() && !_serial.open()) || !receive()) {
			ScheduleClear();
			_serial.close();
			exit_and_cleanup(desc);
			return;
		}

		// Report missing serial frames even while the vehicle is too close for optical flow.
		// Valid short-range reports still refresh the link. Never synthesize observations.
		constexpr hrt_abstime link_timeout = 2000000;
		const bool silent = hrt_elapsed_time(&_last_report) > link_timeout;

		if (silent != _link_lost) {
			_link_lost = silent;

			if (silent) {
				PX4_WARN("No MTF-02P reports on %s", _serial.getPort());
				events::send(events::ID("mtf02p_link_lost"), events::Log::Warning,
					     "No MTF-02P reports. Check sensor power and UART wiring");

			} else {
				events::send(events::ID("mtf02p_link_restored"), events::Log::Info, "MTF-02P reports resumed");
			}
		}
	}

	bool receive()
	{
		uint8_t bytes[128];
		const ssize_t n = _serial.read(bytes, sizeof(bytes));

		if (n < 0 && errno != EAGAIN && errno != EINTR) {
			PX4_ERR("read failed: %d", errno);
			return false;
		}

		if (n <= 0) {
			return true;
		}

		const hrt_abstime now = hrt_absolute_time();
		mtf02p_s m{};
		mtf02p_s last_published{};
		unsigned reports = 0;
		unsigned publish_errors = 0;

		for (ssize_t i = 0; i < n; ++i) {
			if (_mico.feed(bytes[i], m)) {
				m.protocol = mtf02p_s::PROTOCOL_MICOLINK;

			} else if (_msp.feed(bytes[i], now, m)) {
				m.protocol = mtf02p_s::PROTOCOL_MSP;

			} else {
				continue;
			}

			m.timestamp_sample = now;
			m.timestamp = hrt_absolute_time();

			if (_pub.publish(m)) {
				last_published = m;
				++reports;

			} else {
				++publish_errors;
			}
		}

		// A UART backlog has no per-frame timestamp. Never treat it as one integration window.
		MspAiding::Output out{};
		bool range_sent = false;
		bool flow_sent = false;

		if (reports + publish_errors > 1) {
			_aiding.reset_timing();

		} else if (reports == 1 && _aiding.mode() != MspAiding::Disabled) {
			_aiding.convert(last_published, out);

			if (out.range_ready) {
				range_sent = _range_pub.publish(out.range);
				publish_errors += !range_sent;
			}

			if (out.flow_ready && range_sent) {
				out.flow.error_count = _msp.checksum_errors;
				flow_sent = _flow_pub.publish(out.flow);
				publish_errors += !flow_sent;
			}
		}

		pthread_mutex_lock(&_mutex);
		_status.ranges += range_sent;
		_status.flows += flow_sent;

		for (ssize_t i = 0; i < n; ++i) {
			_status.raw[_status.bytes++ % sizeof(_status.raw)] = bytes[i];
		}

		_status.publish_errors += publish_errors;
		_status.errors = _mico.checksum_errors + _msp.checksum_errors;

		if (reports) {
			_last_report = now;
			_status.reports += reports;
			_status.last = last_published;
		}

		pthread_mutex_unlock(&_mutex);
		return true;
	}

	hrt_abstime _last_report{hrt_absolute_time()};
	bool _link_lost{false};
	device::Serial _serial;
	MicoLink _mico;
	MspSensorPair _msp;
	MspAiding _aiding;
	uORB::PublicationMulti<distance_sensor_s> _range_pub{ORB_ID(distance_sensor)};
	uORB::PublicationMulti<sensor_optical_flow_s> _flow_pub{ORB_ID(sensor_optical_flow)};
	uORB::Publication<mtf02p_s> _pub{ORB_ID(mtf02p)};
	pthread_mutex_t _mutex = PTHREAD_MUTEX_INITIALIZER;
	Status _status{};
};

ModuleBase::Descriptor Mtf02p::desc{Mtf02p::task_spawn, Mtf02p::custom_command, Mtf02p::print_usage};

extern "C" __EXPORT int mtf02p_main(int argc, char *argv[])
{
	return ModuleBase::main(Mtf02p::desc, argc, argv);
}
