#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace ak_protocol
{

constexpr uint8_t header_a = 0x41;
constexpr uint8_t header_k = 0x4b;
constexpr size_t state_packet_size = 29;
constexpr size_t command_packet_size = 15;
constexpr size_t crc_size = 2;
constexpr size_t command_vx_offset = 2;
constexpr size_t command_vy_offset = 4;
constexpr size_t command_z_offset = 6;
constexpr size_t command_yaw_offset = 8;
constexpr size_t command_omega_offset = 10;
constexpr size_t command_flags_offset = 12;
constexpr size_t command_crc_offset = 13;
static_assert(command_crc_offset + crc_size == command_packet_size, "AK command layout mismatch");
constexpr uint8_t flag_alive = 0x01;
constexpr uint8_t flag_control = 0x02;
constexpr uint8_t valid_flags = flag_alive | flag_control;
constexpr float linear_scale = 1000.f;
constexpr float angular_scale = 10000.f;
constexpr int16_t yaw_limit = 31416; // round(pi * 10000)

struct Command {
	float vx{NAN};
	float vy{NAN};
	float z{NAN};
	float yaw{NAN};
	float omega{NAN};
	uint8_t orgpi_flags{0};
	bool target_valid{false};

	bool alive() const { return (orgpi_flags & ~valid_flags) == 0 && (orgpi_flags & flag_alive); }
};

inline uint16_t crc16(const uint8_t *data, size_t length)
{
	uint16_t crc = 0xffff;

	for (size_t i = 0; i < length; ++i) {
		crc ^= data[i];

		for (unsigned bit = 0; bit < 8; ++bit) {
			crc = (crc >> 1) ^ ((crc & 1u) ? 0x8408u : 0u);
		}
	}

	return crc;
}

inline void write_u16_le(uint8_t *dst, uint16_t value)
{
	dst[0] = static_cast<uint8_t>(value);
	dst[1] = static_cast<uint8_t>(value >> 8);
}

inline uint16_t read_u16_le(const uint8_t *src)
{
	return static_cast<uint16_t>(src[0]) | (static_cast<uint16_t>(src[1]) << 8);
}

inline int16_t read_i16_le(const uint8_t *src)
{
	int32_t value = read_u16_le(src);

	if (value > INT16_MAX) {
		value -= 0x10000;
	}

	return static_cast<int16_t>(value);
}

inline int16_t quantize(float value, float scale)
{
	const float scaled = value * scale;

	// 半整数向远离零的方向舍入，超出范围时饱和。
	if (scaled >= INT16_MAX) {
		return INT16_MAX;
	}

	if (scaled <= INT16_MIN) {
		return INT16_MIN;
	}

	if (std::isnan(scaled)) {
		return 0;
	}

	return static_cast<int16_t>(roundf(scaled));
}

// State is an EKF local NED sample. Its attitude already maps FRD to NED.
inline bool encode_state(uint8_t (&dst)[state_packet_size], uint64_t timestamp_sample_us,
			 float vx, float vy, float vz, float z, const float q[4])
{
	if (!timestamp_sample_us || timestamp_sample_us > UINT64_MAX / 1000u) {
		return false;
	}

	const uint64_t ns = timestamp_sample_us * 1000u;
	dst[0] = header_a;
	dst[1] = header_k;

	for (unsigned i = 0; i < 8; ++i) {
		dst[2 + i] = static_cast<uint8_t>(ns >>(8 * i));
	}

	const float state[] = {vx, vy, vz, z, q[0], q[1], q[2], q[3]};

	for (unsigned i = 0; i < 8; ++i) {
		if (!std::isfinite(state[i])) {
			return false;
		}

		write_u16_le(&dst[10 + 2 * i], static_cast<uint16_t>(quantize(state[i], i < 4 ? linear_scale : angular_scale)));
	}

	dst[26] = 0; // All px4_flags bits reserved.
	write_u16_le(&dst[27], crc16(dst, 27));
	return true;
}

class CommandParser
{
public:
	bool feed(uint8_t byte, Command &result)
	{
		if (_used == 0) {
			if (byte == header_a) {
				_frame[_used++] = byte;
			}

			return false;
		}

		if (_used == 1 && byte != header_k) {
			_used = (byte == header_a) ? 1 : 0;
			return false;
		}

		_frame[_used++] = byte;

		if (_used < command_packet_size) {
			return false;
		}

		const uint16_t received_crc = read_u16_le(&_frame[command_crc_offset]);

		if (received_crc != crc16(_frame, command_crc_offset)) {
			++_crc_failures;
			resync();
			return false;
		}

		_used = 0;
		result = Command{};
		result.orgpi_flags = _frame[command_flags_offset];

		// A CRC-valid heartbeat or malformed declaration immediately revokes the previous target.
		if (result.orgpi_flags == valid_flags) {
			const int16_t yaw = read_i16_le(&_frame[command_yaw_offset]);

			if (yaw >= -yaw_limit && yaw <= yaw_limit) {
				result.vx = read_i16_le(&_frame[command_vx_offset]) / linear_scale;
				result.vy = read_i16_le(&_frame[command_vy_offset]) / linear_scale;
				result.z = read_i16_le(&_frame[command_z_offset]) / linear_scale;
				constexpr float pi = 3.14159265358979323846f;
				result.yaw = yaw == yaw_limit ? pi : (yaw == -yaw_limit ? -pi : yaw / angular_scale);
				result.omega = read_i16_le(&_frame[command_omega_offset]) / angular_scale;
				result.target_valid = true;
			}
		}

		return true;
	}

	void reset() { _used = 0; }

	uint32_t crc_failures() const { return _crc_failures; }

private:
	void resync()
	{
		// 从错误帧内寻找可能已经读到的下一帧包头。
		for (size_t offset = 1; offset + 1 < command_packet_size; ++offset) {
			if (_frame[offset] == header_a && _frame[offset + 1] == header_k) {
				_used = command_packet_size - offset;
				std::memmove(_frame, &_frame[offset], _used);
				return;
			}
		}

		_used = (_frame[command_packet_size - 1] == header_a) ? 1 : 0;
		_frame[0] = header_a;
	}

	uint8_t _frame[command_packet_size] {};
	size_t _used{0};
	uint32_t _crc_failures{0};
};

} // namespace ak_protocol
