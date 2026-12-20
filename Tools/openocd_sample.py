#!/usr/bin/env python3
"""通过 OpenOCD 的 TCL RPC 端口轮询 MCU RAM，把变量导出为 CSV。

原理：Cortex-M 支持后台内存访问，CPU 全速运行时也能经 SWD 读 RAM，
      因此无需修改固件、无需串口，直接把全局变量落到 CSV。

用法示例：
    # 机架全量通道（vofa_ch 36 + dbg_ext 12），采样 10 秒
    python Tools/openocd_sample.py --preset chassis_full --duration 10

    # 只采 VOFA 通道
    python Tools/openocd_sample.py --preset chassis_vofa --duration 10

    # 指定符号与元素范围，限速 200 Hz
    python Tools/openocd_sample.py --symbol vofa_ch --count 8 --rate 200

    # 复用已在运行的 OpenOCD（调试会话已占用 6666 端口时不重复启动）
    python Tools/openocd_sample.py --attach --preset chassis_full

注意：
    - 目标须为已烧录且与 --axf 一致的固件，否则符号地址对不上；
    - 若固件开启了 D-Cache，调试器读到的可能是陈旧数据（本工程仅开 ICache，无此问题）；
    - CMSIS-DAP 无线调试器 8 MHz SWD 下，48 个 float/帧实测约 250~350 Hz。
"""

import argparse
import csv
import datetime
import os
import re
import shutil
import socket
import struct
import subprocess
import sys
import time

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
DEFAULT_AXF = os.path.join(REPO_ROOT, "MDK-ARM", "output", "ZLLC_2027.axf")
DEFAULT_OUT_DIR = os.path.join(REPO_ROOT, "build", "openocd_csv")

# crt_chassis.cpp 中 vofa_ch 的通道定义（CHASSIS_LOOP_LADRC=1 时为 36 通道）
CHASSIS_VOFA_NAMES = [
    "t_s", "target_vx", "now_vx", "target_vy", "now_vy", "target_omega", "now_omega",
    "steer_angle_0", "steer_angle_1", "steer_angle_2",
    "wheel_omega_0", "wheel_omega_1", "wheel_omega_2",
    "f_cmd_0", "f_cmd_1", "f_cmd_2",
    "power_theory_sum", "power_shrink",
    "force_out_0", "force_out_1", "force_out_2",
    "supercap_power",
    "rotor_torque_0", "rotor_torque_1", "rotor_torque_2",
    "wiggle_status", "wiggle_vx",
    "guard_status", "v_est_fwd", "v_est_lat",
    "guard_shrink_0", "guard_shrink_1", "guard_shrink_2",
    "ladrc_out_force", "ladrc_z1", "ladrc_z2",
]

# crt_chassis.cpp 中 dbg_ext 的通道定义（仅 SWD 导出，不走 UART）
DBG_EXT_NAMES = [
    "force_y", "torque_omega",
    "cmd_raw_vx", "cmd_raw_vy", "cmd_raw_omega",
    "steer_target_0", "steer_target_1", "steer_target_2",
    "wheel_target_0", "wheel_target_1", "wheel_target_2",
    "now_power",
    "steer_tq_cmd_0", "steer_tq_now_0", "steer_mos_temp_0", "steer_rotor_temp_0",
    "steer_out_1", "steer_out_2",
    "dm_angle_raw_0", "dm_omega_raw_0", "ma600_omega_0",
    "y_z1", "y_z2",
    "imu_gyro_x", "imu_gyro_y", "imu_gyro_z",
    "imu_accel_x", "imu_accel_y", "imu_accel_z",
    "imu_roll_deg", "imu_pitch_deg",
    "omega_odom", "chassis_still",
    "yaw_angle", "omega_target_eff", "yaw_hold", "gyro_yaw_bias",
    "steer_scale", "steer_emax",
]

# 每个预置 = 若干 (符号名, 通道名列表) 块
PRESETS = {
    "chassis_vofa": [("vofa_ch", CHASSIS_VOFA_NAMES)],
    "chassis_full": [("vofa_ch", CHASSIS_VOFA_NAMES), ("dbg_ext", DBG_EXT_NAMES)],
}


class OpenOCDClient:
    """OpenOCD TCL RPC 的最小客户端。"""

    def __init__(self, host="127.0.0.1", port=6666, timeout=5.0):
        self.sock = socket.create_connection((host, port), timeout)
        self.sock.settimeout(timeout)

    def close(self):
        try:
            self.sock.close()
        except OSError:
            pass

    def cmd(self, text):
        self.sock.sendall(text.encode() + b"\x1a")
        buf = b""
        while b"\x1a" not in buf:
            chunk = self.sock.recv(65536)
            if not chunk:
                raise ConnectionError("OpenOCD 连接已断开")
            buf += chunk
        out = buf.split(b"\x1a")[0]
        # 部分版本在响应前附带状态字节 0x01
        return out.lstrip(b"\x01").decode(errors="replace").strip()

    def read_words(self, addr, count, retries=5):
        txt = ""
        for _ in range(retries):
            txt = self.cmd(f"mdw 0x{addr:08x} {count}")
            words = []
            for line in txt.splitlines():
                if ":" not in line:
                    continue
                for tok in line.split(":", 1)[1].split():
                    # 链路抖动时 OpenOCD 会回 "ERROR"，只接受 8 位十六进制字
                    if re.fullmatch(r"[0-9a-fA-F]{8}", tok):
                        words.append(int(tok, 16))
            if len(words) >= count:
                return words[:count]
            time.sleep(0.02)
        raise RuntimeError(f"读取 0x{addr:08x} 失败（返回：{txt!r}）")


def resolve_symbol(axf, name):
    """用 arm-none-eabi-nm 解析符号的地址与大小。"""
    nm = shutil.which("arm-none-eabi-nm")
    if not nm:
        sys.exit("未找到 arm-none-eabi-nm，请确保 ARM 工具链在 PATH 中")
    out = subprocess.run(
        [nm, "-S", "-C", "--defined-only", axf],
        capture_output=True, text=True, errors="replace",
    )
    if out.returncode != 0:
        sys.exit(f"nm 解析失败：{out.stderr.strip()}")
    for line in out.stdout.splitlines():
        parts = line.split(None, 3)
        if len(parts) == 4 and parts[3].strip() == name:
            try:
                return int(parts[0], 16), int(parts[1], 16)
            except ValueError:
                continue
    sys.exit(f"符号 {name!r} 未在 {axf} 中找到（固件与 axf 是否一致？）")


def ensure_openocd(args):
    """返回 (client, 进程或 None)。端口已被占用时直接复用。"""
    try:
        client = OpenOCDClient(args.host, args.port, timeout=1.0)
        print(f"[i] 复用已运行的 OpenOCD（{args.host}:{args.port}）")
        return client, None
    except OSError:
        pass

    if not (shutil.which(args.openocd) or os.path.isfile(args.openocd)):
        sys.exit(f"未找到 openocd：{args.openocd}")

    cmd = [
        args.openocd,
        "-f", "interface/cmsis-dap.cfg",
        "-f", "target/stm32h7x.cfg",
        "-c", f"adapter speed {args.speed}",
        "-c", "init",
    ]
    print("[i] 启动 OpenOCD：", " ".join(cmd))
    proc = subprocess.Popen(
        cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
        creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
    )
    for _ in range(100):
        if proc.poll() is not None:
            sys.exit("OpenOCD 启动失败（检查调试器连接）")
        try:
            client = OpenOCDClient(args.host, args.port, timeout=1.0)
            return client, proc
        except OSError:
            time.sleep(0.1)
    proc.terminate()
    sys.exit("等待 OpenOCD 端口超时")


def build_blocks(args):
    """解析每个采样块的 (地址, 通道数, 通道名)，校验通道名与实际大小一致。"""
    if args.preset:
        spec = PRESETS[args.preset]
    else:
        spec = [(args.symbol, None)]

    blocks = []
    for name, names in spec:
        addr, size = resolve_symbol(args.axf, name)
        total = size // 4
        count = args.count or total
        if args.offset + count > total:
            sys.exit(f"越界：{name} 共 {total} 个 float，请求 offset={args.offset} count={count}")
        if names:
            if len(names) != total:
                sys.exit(f"{name} 实际 {total} 个 float，但通道名表有 {len(names)} 项，请同步更新脚本")
            names = names[args.offset:args.offset + count]
        else:
            names = [f"{name}[{i}]" for i in range(args.offset, args.offset + count)]
        blocks.append((addr + args.offset * 4, count, names))
    return blocks


def main():
    ap = argparse.ArgumentParser(description="通过 OpenOCD 导出 MCU 变量到 CSV")
    ap.add_argument("--axf", default=DEFAULT_AXF, help="带调试符号的固件文件")
    ap.add_argument("--symbol", default="vofa_ch", help="全局变量名（非预置模式）")
    ap.add_argument("--count", type=int, default=0, help="每块采样 float 个数，默认取符号大小")
    ap.add_argument("--offset", type=int, default=0, help="从第几个 float 开始")
    ap.add_argument("--preset", choices=sorted(PRESETS), help="预置通道组合")
    ap.add_argument("--rate", type=float, default=0.0, help="限速 Hz，0 表示全速")
    ap.add_argument("--duration", type=float, default=10.0, help="采样时长 s，0 表示不限")
    ap.add_argument("--speed", type=int, default=8000, help="SWD 时钟 kHz")
    ap.add_argument("--port", type=int, default=6666, help="OpenOCD TCL RPC 端口")
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--out", default="", help="输出 CSV 路径")
    ap.add_argument("--openocd", default="openocd", help="openocd 可执行文件")
    ap.add_argument("--attach", action="store_true", help="只复用已运行的 OpenOCD")
    args = ap.parse_args()

    blocks = build_blocks(args)
    total_words = sum(b[1] for b in blocks)

    out_path = args.out or os.path.join(
        DEFAULT_OUT_DIR,
        f"{(args.preset or args.symbol)}_{datetime.datetime.now():%Y%m%d_%H%M%S}.csv",
    )
    os.makedirs(os.path.dirname(os.path.abspath(out_path)), exist_ok=True)

    client, proc = ensure_openocd(args)
    try:
        client.cmd(f"adapter speed {args.speed}")
        time.sleep(0.2)  # 等无线链路稳定后再开始读
        for addr, count, _ in blocks:
            print(f"[i] 0x{addr:08x}  {count} x float")
        print(f"[i] 合计 {total_words} 通道，SWD {args.speed} kHz，时长 {args.duration:g}s")

        header = ["host_time_s"]
        for _, _, names in blocks:
            header += names

        n = 0
        fail_streak = 0
        period = 1.0 / args.rate if args.rate > 0 else 0.0
        t_start = time.perf_counter()
        next_t = t_start
        with open(out_path, "w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(header)
            while True:
                now = time.perf_counter()
                if args.duration > 0 and now - t_start >= args.duration:
                    break
                try:
                    vals = []
                    for addr, count, _ in blocks:
                        vals += client.read_words(addr, count)
                    ts = time.perf_counter() - t_start
                    floats = struct.unpack(f"<{total_words}f", struct.pack(f"<{total_words}I", *vals))
                    writer.writerow([f"{ts:.6f}"] + [f"{v:.9g}" for v in floats])
                    n += 1
                except (RuntimeError, ConnectionError) as exc:
                    fail_streak += 1
                    if fail_streak >= 50:
                        sys.exit(f"连续读取失败，已中止：{exc}")
                    print(f"[!] {exc}", file=sys.stderr)
                    time.sleep(0.02)
                    continue
                fail_streak = 0

                if period:
                    next_t += period
                    delay = next_t - time.perf_counter()
                    if delay > 0:
                        time.sleep(delay)

        elapsed = time.perf_counter() - t_start
        print(f"[✓] {n} 帧 / {elapsed:.2f} s ≈ {n / elapsed:.0f} Hz → {out_path}")
    except KeyboardInterrupt:
        print("\n[!] 已中断")
    finally:
        client.close()
        if proc is not None:
            proc.terminate()
            try:
                proc.wait(timeout=3)
            except subprocess.TimeoutExpired:
                proc.kill()


if __name__ == "__main__":
    main()
