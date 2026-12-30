// SPDX-License-Identifier: BSD-3-Clause
// Standalone host test, independent of PX4 headers and hardware.
#include "../AkProtocol.hpp"
#include <cassert>
#include <cstdio>

using namespace ak_protocol;

int main()
{
	const uint8_t check[] = "123456789";
	assert(crc16(check, 9) == 0x6f91);
	uint8_t frame[state_packet_size] {};
	const float q[] = {0.5f, 0.5f, -0.5f, -0.5f};
	const uint8_t expected[] = {
		0x41, 0x4b, 0x08, 0x1a, 0x99, 0xbe, 0x1c, 0, 0, 0, 0xd2, 0x04, 0xd7, 0xf6, 0x59, 0x01, 0x24, 0xfa,
		0x88, 0x13, 0x88, 0x13, 0x78, 0xec, 0x78, 0xec, 0, 0x35, 0x38
	};
	static_assert(sizeof(expected) == state_packet_size);
	assert(encode_state(frame, 123456789, 1.234f, -2.345f, 0.345f, -1.5f, q));
	assert(memcmp(frame, expected, sizeof(frame)) == 0);
	const float identity[] = {1, 0, 0, 0};
	const uint8_t wide[] = {
		0x41, 0x4b, 0xa8, 0xf0, 0x30, 0xa6, 0x4b, 0x9b, 0xb6, 0x01, 0, 0x80, 0xff, 0x7f, 0, 0, 1, 0, 0x10, 0x27,
		0, 0, 0, 0, 0, 0, 0, 0x5a, 0x42
	};
	static_assert(sizeof(wide) == state_packet_size);
	assert(encode_state(frame, 123456789012345ULL, -90.f, 90.f, 0.f, .001f, identity));
	assert(memcmp(frame, wide, sizeof(frame)) == 0);
	assert(!encode_state(frame, 0, 0, 0, 0, 0, q));
	assert(!encode_state(frame, UINT64_MAX, 0, 0, 0, 0, q));
	assert(!encode_state(frame, 1, NAN, 0, 0, 0, q));
	assert(!encode_state(frame, 1, 0, 0, 0, INFINITY, q));
	const float bad_q[] = {1, 0, NAN, 0};
	assert(!encode_state(frame, 1, 0, 0, 0, 0, bad_q));
	assert(quantize(0.0625f, 1000.f) == 63 && quantize(-0.0625f, 1000.f) == -63);

	static_assert(command_packet_size == 15 && command_crc_offset == 13);
	const uint8_t target[] = {
		0x41, 0x4b, 0xe2, 0x04, 0x3c, 0xf6, 0x2e, 0xfb, 0xa4, 0xc2, 0xc7, 0xcf, 0x03, 0x31, 0x0c
	};
	static_assert(sizeof(target) == command_packet_size);
	CommandParser rx;
	Command cmd{};
	auto feed = [&](const uint8_t *buf, size_t len) {
		int frames = 0;

		for (size_t i = 0; i < len; ++i) {
			frames += rx.feed(buf[i], cmd);
		}

		return frames;
	};

	for (size_t cut = 1; cut < sizeof(target); ++cut) {
		assert(!rx.feed(0x41, cmd));
		assert(feed(target, cut) == 0);
		assert(feed(target + cut, sizeof(target) - cut) == 1);
		assert(cmd.alive() && cmd.target_valid && cmd.orgpi_flags == 3);
		assert(cmd.vx == 1.25f && cmd.vy == -2.5f && cmd.z == -1.234f && cmd.yaw == -1.5708f);
		assert(cmd.omega == -1.2345f);
	}

	uint8_t wire[sizeof(target)];

	for (unsigned i = 0; i < sizeof(target) * 8; ++i) {
		memcpy(wire, target, sizeof(target));
		wire[i / 8] ^= 1u << (i % 8);
		assert(feed(wire, sizeof(wire)) == 0);
		assert(feed(target, sizeof(target)) == 1);
	}

	assert(rx.crc_failures() == 104);
	assert(feed(target, 6) == 0);
	assert(feed(target, sizeof(target)) == 1);
	assert(feed(target, 5) == 0);
	rx.reset();
	assert(feed(target + 5, sizeof(target) - 5) == 0);
	const uint8_t legacy_13[] = {
		0x41, 0x4b, 0xe2, 0x04, 0x3c, 0xf6, 0x2e, 0xfb, 0xa4, 0xc2, 0x03, 0x84, 0xd2
	};
	static_assert(sizeof(legacy_13) == 13);
	assert(feed(legacy_13, sizeof(legacy_13)) == 0);
	assert(feed(target, sizeof(target)) == 1);
	memcpy(wire, target, sizeof(target));

	for (unsigned f = 0; f < 256; ++f) {
		wire[command_flags_offset] = f;
		write_u16_le(wire + command_crc_offset, crc16(wire, command_crc_offset));
		assert(feed(wire, sizeof(wire)) == 1);
		assert(cmd.orgpi_flags == f && cmd.alive() == (f == 1 || f == 3));
		assert(cmd.target_valid == (f == 3));

		if (!cmd.target_valid) {
			assert(std::isnan(cmd.vx) && std::isnan(cmd.vy) && std::isnan(cmd.z) && std::isnan(cmd.yaw)
			       && std::isnan(cmd.omega));
		}
	}

	wire[command_flags_offset] = 3;
	write_u16_le(wire + 2, 0x8000);
	write_u16_le(wire + 4, 0x7fff);

	for (int angle = INT16_MIN; angle <= INT16_MAX; ++angle) {
		write_u16_le(wire + 8, static_cast<uint16_t>(angle));
		write_u16_le(wire + command_crc_offset, crc16(wire, command_crc_offset));
		assert(feed(wire, sizeof(wire)) == 1);
		assert(cmd.target_valid == (angle >= -31416 && angle <= 31416));

		if (cmd.target_valid) {
			assert(cmd.vx == -32.768f && cmd.vy == 32.767f && cmd.z == -1.234f);
			assert(fabsf(cmd.yaw) <= 3.14159266f && fabsf(cmd.yaw - angle / 10000.f) < 1e-5f);
			assert(cmd.omega == -1.2345f);
		}
	}

	write_u16_le(wire + command_yaw_offset, 0);

	for (int omega = INT16_MIN; omega <= INT16_MAX; ++omega) {
		write_u16_le(wire + command_omega_offset, static_cast<uint16_t>(omega));
		write_u16_le(wire + command_crc_offset, crc16(wire, command_crc_offset));
		assert(feed(wire, sizeof(wire)) == 1);
		assert(cmd.target_valid && cmd.omega == omega / angular_scale);
	}

	puts("AK 29/15 PASS: frame bytes, time, CRC, saturation, flags 0..255, all yaw/omega codes and stream recovery");
}
