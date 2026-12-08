#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace ak_protocol
{

constexpr uint8_t header_a = 0x41;
constexpr uint8_t header_k = 0x4b;
constexpr size_t header_size = 2;
constexpr size_t imu_packet_size = 28;
constexpr size_t velocity_packet_size = 16;

static_assert(sizeof(float) == sizeof(uint32_t), "The AK protocol requires 32-bit floats");

struct Velocity {
	float vx;
	float vy;
	float vz;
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

inline void write_float(uint8_t *dst, float value)
{
	uint32_t bits;
	std::memcpy(&bits, &value, sizeof(bits));

	for (size_t i = 0; i < sizeof(bits); ++i) {
		dst[i] = static_cast<uint8_t>(bits >>(8 * i));
	}
}

inline bool read_finite_float(const uint8_t *src, float &value)
{
	uint32_t bits = 0;

	for (size_t i = 0; i < sizeof(bits); ++i) {
		bits |= static_cast<uint32_t>(src[i]) << (8 * i);
	}

	// Reject IEEE 754 infinities and NaNs before using the received value.
	if ((bits & 0x7f800000u) == 0x7f800000u) {
		return false;
	}

	std::memcpy(&value, &bits, sizeof(bits));
	return true;
}

inline void encode_imu(uint8_t *dst, const float gyro[3], const float accel[3])
{
	dst[0] = header_a;
	dst[1] = header_k;

	for (size_t axis = 0; axis < 3; ++axis) {
		write_float(&dst[header_size + axis * sizeof(float)], gyro[axis]);
		write_float(&dst[header_size + (axis + 3) * sizeof(float)], accel[axis]);
	}

	const uint16_t crc = crc16(dst, imu_packet_size - 2);
	dst[imu_packet_size - 2] = static_cast<uint8_t>(crc);
	dst[imu_packet_size - 1] = static_cast<uint8_t>(crc >> 8);
}

class VelocityParser
{
public:
	bool feed(uint8_t byte, Velocity &result)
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

		if (_used < velocity_packet_size) {
			return false;
		}

		const size_t payload_end = velocity_packet_size - 2;
		const uint16_t received_crc = static_cast<uint16_t>(_frame[payload_end])
					      | (static_cast<uint16_t>(_frame[payload_end + 1]) << 8);

		if (received_crc != crc16(_frame, payload_end)) {
			++_crc_failures;
			resync();
			return false;
		}

		_used = 0;
		Velocity decoded{};

		if (!read_finite_float(&_frame[header_size], decoded.vx)
		    || !read_finite_float(&_frame[header_size + sizeof(float)], decoded.vy)
		    || !read_finite_float(&_frame[header_size + 2 * sizeof(float)], decoded.vz)) {
			++_nonfinite_packets;
			return false;
		}

		result = decoded;
		return true;
	}

	uint32_t crc_failures() const { return _crc_failures; }
	uint32_t nonfinite_packets() const { return _nonfinite_packets; }

private:
	void resync()
	{
		// Keep a possible next packet already buffered inside the failed candidate.
		for (size_t offset = 1; offset + 1 < velocity_packet_size; ++offset) {
			if (_frame[offset] == header_a && _frame[offset + 1] == header_k) {
				_used = velocity_packet_size - offset;
				std::memmove(_frame, &_frame[offset], _used);
				return;
			}
		}

		_used = (_frame[velocity_packet_size - 1] == header_a) ? 1 : 0;
		_frame[0] = header_a;
	}

	uint8_t _frame[velocity_packet_size] {};
	size_t _used{0};
	uint32_t _crc_failures{0};
	uint32_t _nonfinite_packets{0};
};

} // namespace ak_protocol
