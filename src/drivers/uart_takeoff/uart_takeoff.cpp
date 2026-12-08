// Prototype module for PX4: UART2/GPS2 altitude-only takeoff packet.
// Packet v1 (9 bytes): A5 5A 01 00 SEQ_LO SEQ_HI 01 CRC_LO CRC_HI
// CRC-16/CCITT-FALSE: init FFFF, poly 1021, over bytes 0..6.
// CRC and a 16-bit sequence are NOT authentication or reboot-safe anti-replay.
// Target: 0.7 m relative to takeoff. Horizontal drift is uncontrolled.

#include <commander/px4_custom_mode.h>
#include <drivers/drv_hrt.h>
#include <px4_platform_common/atomic.h>
#include <px4_platform_common/getopt.h>
#include <px4_platform_common/log.h>
#include <px4_platform_common/module.h>
#include <px4_platform_common/posix.h>
#include <px4_platform_common/tasks.h>
#include <uORB/Publication.hpp>
#include <uORB/Subscription.hpp>
#include <uORB/topics/manual_control_setpoint.h>
#include <uORB/topics/uart_altitude_request.h>
#include <uORB/topics/uart_altitude_status.h>
#include <uORB/topics/vehicle_command.h>
#include <uORB/topics/vehicle_command_ack.h>
#include <uORB/topics/vehicle_local_position.h>
#include <uORB/topics/vehicle_status.h>

#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

class UartTakeoff : public ModuleBase
{
public:
    static Descriptor desc;

    UartTakeoff(const char *device, int baud, bool active) :
        _baud(baud),
        _active(active),
        _active_until_us(active ? hrt_absolute_time() + ACTIVE_WINDOW_US : 0)
    {
        std::strncpy(_device, device, sizeof(_device) - 1);
    }

    static int task_spawn(int argc, char *argv[])
    {
        desc.task_id = px4_task_spawn_cmd("uart_takeoff", SCHED_DEFAULT,
                                          SCHED_PRIORITY_DEFAULT, 6144,
                                          (px4_main_t)&run_trampoline,
                                          (char *const *)argv);

        if (desc.task_id < 0) {
            desc.task_id = -1;
            return -errno;
        }

        return 0;
    }

    static int run_trampoline(int argc, char *argv[])
    {
        return ModuleBase::run_trampoline_impl(desc,
        [](int ac, char *av[]) -> ModuleBase * { return instantiate(ac, av); },
        argc, argv);
    }

    static UartTakeoff *instantiate(int argc, char *argv[])
    {
        const char *device = "/dev/ttyS1";
        int baud = 115200;
        bool active = false;
        int myoptind = 1;
        const char *myoptarg = nullptr;
        int ch;

        while ((ch = px4_getopt(argc, argv, "d:b:a", &myoptind, &myoptarg)) != EOF) {
            switch (ch) {
            case 'd':
                device = myoptarg;
                break;

            case 'b':
                baud = static_cast<int>(std::strtol(myoptarg, nullptr, 10));
                break;

            case 'a':
                active = true;
                break;

            default:
                return nullptr;
            }
        }

        if (std::strlen(device) >= 32 || (baud != 57600 && baud != 115200)) {
            PX4_ERR("device name too long or unsupported baudrate");
            return nullptr;
        }

        return new UartTakeoff(device, baud, active);
    }

    static int custom_command(int argc, char *argv[])
    {
        return print_usage("unknown command");
    }

    static int print_usage(const char *reason = nullptr)
    {
        if (reason) { PX4_WARN("%s", reason); }

        PRINT_MODULE_DESCRIPTION(
            R"DESCR_STR(Receive the v1 UART altitude-only takeoff packet.
            By default valid packets are logged only. With -a, one attempt is
            allowed in the first 30 seconds. A modified Altitude Cruise flight
            task climbs to 0.7 m and holds altitude without X/Y position hold.
            RC mode switching to Altitude mode takes over. This prototype is
            unauthenticated and must be tested in simulation first.)DESCR_STR");
        PRINT_MODULE_USAGE_NAME("uart_takeoff", "driver");
        PRINT_MODULE_USAGE_COMMAND("start");
        PRINT_MODULE_USAGE_PARAM_STRING('d', "/dev/ttyS1", "<device>", "UART device", true);
        PRINT_MODULE_USAGE_PARAM_INT('b', 115200, 57600, 115200, "Baudrate", true);
        PRINT_MODULE_USAGE_PARAM_FLAG('a', "Enable takeoff command (default: receive only)", true);
        PRINT_MODULE_USAGE_DEFAULT_COMMANDS();
        return 0;
    }

    int print_status() override
    {
        const char *window = !_active ? "disabled" :
                             (_trigger_used.load() ? "used" :
                              (hrt_absolute_time() < _active_until_us ? "open" : "expired"));

        PX4_INFO("port=%s baud=%d altitude_target=0.7m flight_commands=%s trigger_window=%s valid_frames=%u takeoff_attempts=%u",
                 _device, _baud, _active ? "on" : "off", window,
                 static_cast<unsigned>(_valid_frames.load()),
                 static_cast<unsigned>(_takeoff_attempts.load()));
        return 0;
    }

    void run() override
    {
        _fd = ::open(_device, O_RDWR | O_NOCTTY | O_NONBLOCK);

        if (_fd < 0) {
            PX4_ERR("open %s failed: %d", _device, errno);
            return;
        }

        if (!configure_port()) {
            ::close(_fd);
            _fd = -1;
            return;
        }

        PX4_INFO("listening on %s @ %d, flight commands %s%s",
                 _device, _baud, _active ? "enabled" : "disabled",
                 _active ? " (one attempt within 30 seconds)" : "");

        while (!should_exit()) {
            pollfd pfd{};
            pfd.fd = _fd;
            pfd.events = POLLIN;
            const int ret = ::poll(&pfd, 1, 100);

            if (ret < 0) {
                if (errno == EINTR) { continue; }
                PX4_ERR("poll failed: %d", errno);
                break;
            }

            if (ret == 0) { continue; }

            if (pfd.revents & (POLLERR | POLLHUP | POLLNVAL)) {
                PX4_ERR("UART unavailable; PX4 mode and configured failsafes remain in control");
                break;
            }

            if (pfd.revents & POLLIN) {
                uint8_t bytes[64];
                const ssize_t count = ::read(_fd, bytes, sizeof(bytes));

                if (count > 0) {
                    for (ssize_t i = 0; i < count; ++i) { receive_byte(bytes[i]); }

                } else if (count < 0 && errno != EAGAIN && errno != EINTR) {
                    PX4_ERR("read failed: %d", errno);
                    break;
                }
            }
        }

        ::close(_fd);
        _fd = -1;
    }

private:
    static constexpr size_t FRAME_SIZE = 9;
    static constexpr hrt_abstime ACTIVE_WINDOW_US = 30ULL * 1000000ULL;
    static constexpr float TARGET_HEIGHT_M = 0.7f;

    static uint16_t crc16(const uint8_t *data, size_t length)
    {
        uint16_t crc = 0xffff;

        for (size_t i = 0; i < length; ++i) {
            crc ^= static_cast<uint16_t>(data[i]) << 8;

            for (int bit = 0; bit < 8; ++bit) {
                crc = (crc & 0x8000) ? static_cast<uint16_t>((crc << 1) ^ 0x1021)
                      : static_cast<uint16_t>(crc << 1);
            }
        }

        return crc;
    }

    bool configure_port()
    {
        termios config{};

        if (::tcgetattr(_fd, &config) != 0) {
            PX4_ERR("tcgetattr failed: %d", errno);
            return false;
        }

        config.c_iflag = 0;
        config.c_oflag = 0;
        config.c_lflag = 0;
        config.c_cflag &= ~(CSIZE | PARENB | CSTOPB);
        config.c_cflag |= CS8 | CLOCAL | CREAD;

#ifdef CRTSCTS
        config.c_cflag &= ~CRTSCTS;
#endif

        config.c_cc[VMIN] = 0;
        config.c_cc[VTIME] = 0;
        const speed_t speed = (_baud == 57600) ? B57600 : B115200;

        if (::cfsetispeed(&config, speed) != 0 ||
            ::cfsetospeed(&config, speed) != 0 ||
            ::tcsetattr(_fd, TCSANOW, &config) != 0) {
            PX4_ERR("set UART mode failed: %d", errno);
            return false;
        }

        return true;
    }

    void receive_byte(uint8_t byte)
    {
        const hrt_abstime now = hrt_absolute_time();

        if (_used != 0 && now - _last_byte_us > 200000) { _used = 0; }
        _last_byte_us = now;

        if (_used == 0) {
            if (byte == 0xa5) { _frame[_used++] = byte; }
            return;
        }

        if (_used == 1 && byte != 0x5a) {
            _used = 0;
            if (byte == 0xa5) { _frame[_used++] = byte; }
            return;
        }

        _frame[_used++] = byte;

        if (_used == FRAME_SIZE) {
            process_frame();
            _used = 0;
        }
    }

    void process_frame()
    {
        if (_frame[2] != 1 || _frame[3] != 0 || _frame[6] != 1) { return; }

        const uint16_t received_crc = static_cast<uint16_t>(_frame[7]) |
                                      static_cast<uint16_t>(_frame[8]) << 8;

        if (crc16(_frame, 7) != received_crc) { return; }

        const uint16_t sequence = static_cast<uint16_t>(_frame[4]) |
                                  static_cast<uint16_t>(_frame[5]) << 8;

        // Strictly increasing within this module run. This is not authentication,
        // and a restart still resets the sequence history.
        if (sequence == 0 || (_have_last_sequence && sequence <= _last_sequence)) { return; }

        _have_last_sequence = true;
        _last_sequence = sequence;
        _valid_frames.fetch_add(1);
        PX4_INFO("valid altitude frame seq=%u", static_cast<unsigned>(sequence));

        if (!_active || _trigger_used.load()) { return; }

        if (hrt_absolute_time() >= _active_until_us) {
            if (!_window_expired_reported) {
                PX4_WARN("takeoff trigger window expired; restart explicitly to open a new window");
                _window_expired_reported = true;
            }

            return;
        }

        // Consume the one permitted attempt even if PX4 refuses it. Retrying
        // requires an operator to stop and explicitly restart with -a.
        _trigger_used.store(true);
        _takeoff_attempts.fetch_add(1);
        request_altitude_takeoff(sequence);
    }

    bool send_vehicle_command(uint32_t command, const vehicle_status_s &status,
                              float param1 = NAN, float param2 = NAN, float param3 = NAN)
    {
        vehicle_command_s msg{};
        msg.timestamp = hrt_absolute_time();
        msg.command = command;
        msg.param1 = param1;
        msg.param2 = param2;
        msg.param3 = param3;
        msg.param4 = NAN;
        msg.param5 = NAN;
        msg.param6 = NAN;
        msg.param7 = NAN;
        msg.source_system = status.system_id;
        msg.target_system = status.system_id;
        msg.source_component = status.component_id;
        msg.target_component = status.component_id;
        msg.from_external = false;
        return _command_pub.publish(msg);
    }

    static bool wait_accepted(uint32_t command, hrt_abstime sent_at,
                              uORB::SubscriptionData<vehicle_command_ack_s> &ack_sub)
    {
        const hrt_abstime start = hrt_absolute_time();

        while (hrt_absolute_time() - start < 500000) {
            if (ack_sub.update()) {
                const vehicle_command_ack_s &ack = ack_sub.get();

                if (ack.command != command || ack.timestamp < sent_at) { continue; }

                if (ack.result == vehicle_command_ack_s::VEHICLE_CMD_RESULT_ACCEPTED) { return true; }
                if (ack.result == vehicle_command_ack_s::VEHICLE_CMD_RESULT_IN_PROGRESS) { continue; }

                PX4_WARN("command %u rejected, result=%u", static_cast<unsigned>(command),
                         static_cast<unsigned>(ack.result));
                return false;
            }

            px4_usleep(10000);
        }

        return false;
    }

    static bool rc_centered(const manual_control_setpoint_s &manual, hrt_abstime now)
    {
        return manual.valid && manual.data_source == manual_control_setpoint_s::SOURCE_RC &&
               manual.timestamp != 0 && now >= manual.timestamp && now - manual.timestamp <= 500000 &&
               std::isfinite(manual.roll) && std::fabs(manual.roll) < 0.12f &&
               std::isfinite(manual.pitch) && std::fabs(manual.pitch) < 0.12f &&
               std::isfinite(manual.yaw) && std::fabs(manual.yaw) < 0.12f &&
               std::isfinite(manual.throttle) && std::fabs(manual.throttle) < 0.12f;
    }

    static bool ready_to_arm(const vehicle_status_s &status, const vehicle_local_position_s &position,
                             const manual_control_setpoint_s &manual)
    {
        const hrt_abstime now = hrt_absolute_time();

        return status.vehicle_type == vehicle_status_s::VEHICLE_TYPE_ROTARY_WING &&
               status.arming_state == vehicle_status_s::ARMING_STATE_DISARMED &&
               status.pre_flight_checks_pass && !status.failsafe &&
               status.timestamp != 0 && now >= status.timestamp && now - status.timestamp <= 1000000 &&
               position.timestamp != 0 && now >= position.timestamp && now - position.timestamp <= 1000000 &&
               position.z_valid && position.v_z_valid && std::isfinite(position.z) &&
               std::isfinite(position.vz) && std::isfinite(position.heading) &&
               rc_centered(manual, now);
    }

    static bool wait_for_altitude_mode(vehicle_status_s &ready_status)
    {
        uORB::SubscriptionData<vehicle_status_s> status_sub{ORB_ID(vehicle_status)};
        uORB::SubscriptionData<vehicle_local_position_s> position_sub{ORB_ID(vehicle_local_position)};
        uORB::SubscriptionData<manual_control_setpoint_s> manual_sub{ORB_ID(manual_control_setpoint)};
        const hrt_abstime start = hrt_absolute_time();

        while (hrt_absolute_time() - start < 700000) {
            status_sub.update();
            position_sub.update();
            manual_sub.update();
            const vehicle_status_s &status = status_sub.get();

            if (ready_to_arm(status, position_sub.get(), manual_sub.get()) &&
                status.nav_state == vehicle_status_s::NAVIGATION_STATE_ALTITUDE_CRUISE) {
                ready_status = status;
                return true;
            }

            if (status.arming_state != vehicle_status_s::ARMING_STATE_DISARMED || status.failsafe ||
                !status.pre_flight_checks_pass) {
                return false;
            }

            px4_usleep(10000);
        }

        return false;
    }

    enum class ArmOutcome { ArmedAltitudeCruise, ArmedUnexpected, NotArmed };

    static ArmOutcome wait_for_arm_state()
    {
        uORB::SubscriptionData<vehicle_status_s> status_sub{ORB_ID(vehicle_status)};
        const hrt_abstime start = hrt_absolute_time();

        while (hrt_absolute_time() - start < 1500000) {
            status_sub.update();
            const vehicle_status_s &status = status_sub.get();

            if (status.timestamp != 0 && hrt_absolute_time() - status.timestamp <= 1000000 &&
                status.arming_state == vehicle_status_s::ARMING_STATE_ARMED) {
                return status.nav_state == vehicle_status_s::NAVIGATION_STATE_ALTITUDE_CRUISE && !status.failsafe ?
                       ArmOutcome::ArmedAltitudeCruise : ArmOutcome::ArmedUnexpected;
            }

            px4_usleep(10000);
        }

        return ArmOutcome::NotArmed;
    }

    static bool wait_for_task_state(uint32_t request_id, uint8_t wanted,
                                    uORB::SubscriptionData<uart_altitude_status_s> &task_status_sub,
                                    hrt_abstime sent_at, hrt_abstime timeout_us)
    {
        const hrt_abstime start = hrt_absolute_time();

        while (hrt_absolute_time() - start < timeout_us) {
            if (task_status_sub.update()) {
                const uart_altitude_status_s &reply = task_status_sub.get();

                if (reply.request_id != request_id || reply.timestamp < sent_at) { continue; }
                if (reply.state == wanted ||
                    (wanted == uart_altitude_status_s::STATE_ACTIVE &&
                     reply.state == uart_altitude_status_s::STATE_REACHED)) { return true; }
                if (reply.state == uart_altitude_status_s::STATE_REJECTED ||
                    reply.state == uart_altitude_status_s::STATE_CANCELLED) { return false; }
            }

            px4_usleep(10000);
        }

        return false;
    }

    bool publish_task_request(uint32_t request_id, uint8_t action)
    {
        uart_altitude_request_s request{};
        request.timestamp = hrt_absolute_time();
        request.request_id = request_id;
        request.action = action;
        request.height_m = TARGET_HEIGHT_M;
        return _task_request_pub.publish(request);
    }

    void request_altitude_takeoff(uint16_t sequence)
    {
        uORB::SubscriptionData<vehicle_status_s> status_sub{ORB_ID(vehicle_status)};
        uORB::SubscriptionData<vehicle_local_position_s> position_sub{ORB_ID(vehicle_local_position)};
        uORB::SubscriptionData<manual_control_setpoint_s> manual_sub{ORB_ID(manual_control_setpoint)};
        uORB::SubscriptionData<uart_altitude_status_s> task_status_sub{ORB_ID(uart_altitude_status)};
        const vehicle_status_s &status = status_sub.get();
        const vehicle_local_position_s &position = position_sub.get();
        const manual_control_setpoint_s &manual = manual_sub.get();

        if (!ready_to_arm(status, position, manual)) {
            PX4_WARN("altitude takeoff refused: state, vertical estimate or centered RC not ready");
            return;
        }

        uORB::SubscriptionData<vehicle_command_ack_s> ack_sub{ORB_ID(vehicle_command_ack)};
        const hrt_abstime mode_sent_at = hrt_absolute_time();

        if (!send_vehicle_command(vehicle_command_s::VEHICLE_CMD_DO_SET_MODE, status,
                                  1.f, static_cast<float>(PX4_CUSTOM_MAIN_MODE_ALTITUDE_CRUISE), 0.f) ||
            !wait_accepted(vehicle_command_s::VEHICLE_CMD_DO_SET_MODE, mode_sent_at, ack_sub)) {
            PX4_WARN("Altitude Cruise mode rejected or timed out");
            return;
        }

        vehicle_status_s ready_status{};

        if (!wait_for_altitude_mode(ready_status)) {
            PX4_WARN("Altitude Cruise mode or vehicle readiness changed before arming");
            return;
        }

        const uint32_t request_id = (static_cast<uint32_t>(hrt_absolute_time()) ^
                                     (static_cast<uint32_t>(sequence) << 16)) | 1u;
        const hrt_abstime prepare_sent_at = hrt_absolute_time();

        if (!publish_task_request(request_id, uart_altitude_request_s::ACTION_PREPARE) ||
            !wait_for_task_state(request_id, uart_altitude_status_s::STATE_PREPARED,
                                 task_status_sub, prepare_sent_at, 700000)) {
            PX4_WARN("altitude flight task did not prepare; arming cancelled");
            return;
        }

        uORB::SubscriptionData<vehicle_status_s> final_status_sub{ORB_ID(vehicle_status)};
        uORB::SubscriptionData<vehicle_local_position_s> final_position_sub{ORB_ID(vehicle_local_position)};
        uORB::SubscriptionData<manual_control_setpoint_s> final_manual_sub{ORB_ID(manual_control_setpoint)};
        const vehicle_status_s &final_status = final_status_sub.get();

        if (final_status.nav_state != vehicle_status_s::NAVIGATION_STATE_ALTITUDE_CRUISE ||
            !ready_to_arm(final_status, final_position_sub.get(), final_manual_sub.get())) {
            publish_task_request(request_id, uart_altitude_request_s::ACTION_CANCEL);
            PX4_WARN("altitude takeoff cancelled: readiness changed before arming");
            return;
        }

        // No force-arm magic number is used: Commander retains its normal checks.
        const hrt_abstime arm_sent_at = hrt_absolute_time();

        if (!send_vehicle_command(vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM, final_status,
                                  static_cast<float>(vehicle_command_s::ARMING_ACTION_ARM), 0.f)) {
            PX4_ERR("could not publish arming command");
            publish_task_request(request_id, uart_altitude_request_s::ACTION_CANCEL);
            return;
        }

        const bool arm_ack = wait_accepted(vehicle_command_s::VEHICLE_CMD_COMPONENT_ARM_DISARM,
                                           arm_sent_at, ack_sub);
        const ArmOutcome outcome = wait_for_arm_state();

        if (outcome == ArmOutcome::ArmedUnexpected) {
            PX4_ERR("ARMED but mode changed or failsafe active; RC/PX4 remain in control");

        } else if (outcome == ArmOutcome::NotArmed) {
            publish_task_request(request_id, uart_altitude_request_s::ACTION_CANCEL);
            PX4_WARN("not armed after request; check QGroundControl arming report");

        } else {
            if (!wait_for_task_state(request_id, uart_altitude_status_s::STATE_ACTIVE,
                                     task_status_sub, prepare_sent_at, 700000)) {
                PX4_ERR("ARMED but altitude task not active; switch RC to Altitude and disarm if on ground");

            } else {
                PX4_INFO("altitude task active; target=0.7m, no horizontal position hold");
            }

            if (!arm_ack) { PX4_WARN("arm state confirmed but command ACK missing or rejected"); }
        }
    }

    char _device[32]{};
    int _baud{115200};
    bool _active{false};
    const hrt_abstime _active_until_us{0};
    px4::atomic_bool _trigger_used{false};
    bool _window_expired_reported{false};
    int _fd{-1};
    uint8_t _frame[FRAME_SIZE]{};
    size_t _used{0};
    hrt_abstime _last_byte_us{0};
    uint16_t _last_sequence{0};
    bool _have_last_sequence{false};
    px4::atomic<uint32_t> _valid_frames{0};
    px4::atomic<uint32_t> _takeoff_attempts{0};
    uORB::Publication<vehicle_command_s> _command_pub{ORB_ID(vehicle_command)};
    uORB::Publication<uart_altitude_request_s> _task_request_pub{ORB_ID(uart_altitude_request)};
};

ModuleBase::Descriptor UartTakeoff::desc{UartTakeoff::task_spawn,
                                         UartTakeoff::custom_command,
                                         UartTakeoff::print_usage};

extern "C" __EXPORT int uart_takeoff_main(int argc, char *argv[])
{
    return ModuleBase::main(UartTakeoff::desc, argc, argv);
}
