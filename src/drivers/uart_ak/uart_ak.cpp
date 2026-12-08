#include "AkProtocol.hpp"

#include <drivers/drv_hrt.h>
#include <px4_platform_common/Serial.hpp>
#include <px4_platform_common/defines.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/px4_work_queue/ScheduledWorkItem.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/sensor_combined.h>

#include <cerrno>
#include <pthread.h>

// 通过板载串口 1（TELEM1）发送 IMU 样本，接收的速度值用于诊断。
class UartAk : public ModuleBase, public px4::ScheduledWorkItem
{
public:
	static Descriptor desc;

	UartAk() : ScheduledWorkItem(MODULE_NAME, px4::serial_port_to_wq(serial_device)) {}

	~UartAk() override
	{
		pthread_mutex_destroy(&_status_mutex);
	}

	static int task_spawn(int argc, char *argv[])
	{
		UartAk *instance = new UartAk();

		if (!instance) {
			PX4_ERR("allocation failed");
			return PX4_ERROR;
		}

		desc.object.store(instance);
		desc.task_id = task_id_is_work_queue;
		// 串口工作队列每 10 ms 处理一次非阻塞收发。
		instance->ScheduleOnInterval(imu_period_us);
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

		PRINT_MODULE_DESCRIPTION(
			"Send FLU IMU data and decode AK velocity frames for bench diagnostics.");
		PRINT_MODULE_USAGE_NAME("uart_ak", "driver");
		PRINT_MODULE_USAGE_COMMAND("start");
		PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
		return PX4_OK;
	}

	int print_status() override
	{
		// 工作队列会更新计数器。加锁复制一份完整的状态供命令行显示。
		pthread_mutex_lock(&_status_mutex);
		const LinkStatus status = _status;
		pthread_mutex_unlock(&_status_mutex);

		PX4_INFO("%s: %u baud, 8N1, IMU nominal %u Hz",
			 serial_device, static_cast<unsigned>(baudrate), static_cast<unsigned>(imu_rate_hz));

		float mean_rate = 0.f;

		if (status.last_imu_at > status.first_imu_at) {
			mean_rate = static_cast<float>(status.imu_packets - 1) * 1e6f /
				    static_cast<float>(status.last_imu_at - status.first_imu_at);
		}

		PX4_INFO("IMU TX: %u frames, %.1f Hz average since first frame",
			 static_cast<unsigned>(status.imu_packets), static_cast<double>(mean_rate));

		PX4_INFO("Velocity RX: %u frames, %u CRC errors, %u nonfinite frames",
			 static_cast<unsigned>(status.velocity_packets),
			 static_cast<unsigned>(status.crc_failures),
			 static_cast<unsigned>(status.nonfinite_packets));

		if (status.velocity_packets > 0) {
			PX4_INFO("Last raw velocity: vx=%.6f vy=%.6f vz=%.6f",
				 static_cast<double>(status.last_velocity.vx),
				 static_cast<double>(status.last_velocity.vy),
				 static_cast<double>(status.last_velocity.vz));
		}

		return PX4_OK;
	}

private:
	static constexpr char serial_device[] = CONFIG_BOARD_SERIAL_TEL1;
	static constexpr uint32_t baudrate = 115200;
	static constexpr uint32_t imu_rate_hz = 100;
	static constexpr uint32_t imu_period_us = 1000000 / imu_rate_hz;

	struct LinkStatus {
		ak_protocol::Velocity last_velocity{};
		hrt_abstime first_imu_at{0};
		hrt_abstime last_imu_at{0};
		uint32_t imu_packets{0};
		uint32_t velocity_packets{0};
		uint32_t crc_failures{0};
		uint32_t nonfinite_packets{0};
	};

	void Run() override
	{
		// NuttX 按任务组查找文件描述符，串口的打开、读写和关闭都在此工作队列执行。
		if (should_exit() || (!_serial.isOpen() && !_serial.open()) ||
		    !receive_velocity() || !send_imu()) {
			// 先取消后续调度，再关闭串口并释放模块实例。
			ScheduleClear();
			_serial.close();
			exit_and_cleanup(desc);
		}
	}

	bool receive_velocity()
	{
		// 在 115200 波特率、8N1 下，每 10 ms 最多约收到 116 字节。
		uint8_t bytes[256];
		const ssize_t count = _serial.read(bytes, sizeof(bytes));

		if (count < 0 && errno != EAGAIN && errno != EINTR) {
			PX4_ERR("UART read failed: %d", errno);
			return false;
		}

		if (count <= 0) {
			return true;
		}

		ak_protocol::Velocity last_velocity{};
		uint32_t valid_packets = 0;

		// 一次读取可能包含半帧或多帧。解析器跨多次读取保留组帧状态。
		for (ssize_t i = 0; i < count; ++i) {
			if (_parser.feed(bytes[i], last_velocity)) {
				++valid_packets;
			}
		}

		pthread_mutex_lock(&_status_mutex);
		_status.crc_failures = _parser.crc_failures();
		_status.nonfinite_packets = _parser.nonfinite_packets();

		if (valid_packets > 0) {
			// 保存最近一帧解码后的速度原值，供 status 命令查看。
			_status.last_velocity = last_velocity;
			_status.velocity_packets += valid_packets;
		}

		pthread_mutex_unlock(&_status_mutex);
		return true;
	}

	bool prepare_imu()
	{
		// 仅发送新收到且加速度计时间有效的组合 IMU 样本。
		sensor_combined_s sample{};

		if (!_imu_sub.update(&sample) || sample.timestamp == 0 ||
		    sample.accelerometer_timestamp_relative == sensor_combined_s::RELATIVE_TIMESTAMP_INVALID) {
			return false;
		}

		// 将 PX4 机体系 FRD（前、右、下）转换为上位机使用的 FLU（前、左、上）。
		// 保留加速度计测得的比力，由上位机估计器处理重力项。
		const float gyro[] = {sample.gyro_rad[0], -sample.gyro_rad[1], -sample.gyro_rad[2]};
		const float accel[] = {sample.accelerometer_m_s2[0], -sample.accelerometer_m_s2[1], -sample.accelerometer_m_s2[2]};

		for (size_t axis = 0; axis < 3; ++axis) {
			if (!PX4_ISFINITE(gyro[axis]) || !PX4_ISFINITE(accel[axis])) {
				return false;
			}
		}

		ak_protocol::encode_imu(_imu_frame, gyro, accel);
		_tx_offset = 0;
		return true;
	}

	bool send_imu()
	{
		// 发送偏移等于帧长时，缓冲区可以装入下一个样本。
		if (_tx_offset == sizeof(_imu_frame) && !prepare_imu()) {
			return true;
		}

		// 若上一帧只写入了一部分，先写完剩余字节，再发送新样本。
		const ssize_t written = _serial.write(_imu_frame + _tx_offset, sizeof(_imu_frame) - _tx_offset);

		if (written < 0 && errno != EAGAIN && errno != EINTR) {
			PX4_ERR("UART write failed: %d", errno);
			return false;
		}

		if (written <= 0) {
			// 如果这一帧还没有任何字节写入串口驱动，就丢弃该样本。
			if (_tx_offset == 0) {
				_tx_offset = sizeof(_imu_frame);
			}

			return true;
		}

		_tx_offset += static_cast<size_t>(written);

		if (_tx_offset == sizeof(_imu_frame)) {
			// 状态中的发送频率按完整写入串口驱动的帧统计。
			const hrt_abstime now = hrt_absolute_time();
			pthread_mutex_lock(&_status_mutex);

			if (_status.imu_packets == 0) {
				_status.first_imu_at = now;
			}

			_status.last_imu_at = now;
			++_status.imu_packets;
			pthread_mutex_unlock(&_status_mutex);
		}

		return true;
	}

	device::Serial _serial{serial_device, baudrate, ByteSize::EightBits, Parity::None,
		       StopBits::One, FlowControl::Disabled};
	uORB::Subscription _imu_sub{ORB_ID(sensor_combined)};
	ak_protocol::VelocityParser _parser;
	uint8_t _imu_frame[ak_protocol::imu_packet_size] {};
	size_t _tx_offset{sizeof(_imu_frame)};
	pthread_mutex_t _status_mutex = PTHREAD_MUTEX_INITIALIZER;
	LinkStatus _status{};
};

ModuleBase::Descriptor UartAk::desc{UartAk::task_spawn, UartAk::custom_command, UartAk::print_usage};

extern "C" __EXPORT int uart_ak_main(int argc, char *argv[])
{
	return ModuleBase::main(UartAk::desc, argc, argv);
}
