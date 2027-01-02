#!/usr/bin/env python3
"""
2027 重装工程机器人 — 全套在线/连线自检脚本 (双模式)

支持两种固件协议自动识别：
1. selftest 模式 (bringup_selftest.hex, 110 B, 28 路 CH0..CH27)：
   - 绝对零力矩安全自检：逐台判定 9 台电机在线状态、DM4310 错误码、3 路 FDCAN 错线/未知 ID 抓包、
     DT7 在线/档位/摇杆回中、BMI088 温度、裁判系统（可选），以及 Yaw 正前方 zero_angle 辅助读数。
   - 配合 --port 支持交互式手转方向校验 (--interactive) 与单次清错指令下发。
2. caliper 模式 (caliper.hex, 114 B, 28 路 CH0..CH27)：
   - 兼容现有整车固件的聚合状态位与链路健康检查。

输入源支持：
- --port <COM8|/dev/ttyACM0>   直连串口实时采集（需要 pyserial）
- --seria-url <http://...>     轮询 seria External API（如 http://127.0.0.1:17420）
- --raw-file <capture.bin>     离线解析二进制原始抓包
- --hex-file <capture.txt>     离线解析空格/换行分隔的十六进制抓包
- --csv-file <export.csv>      离线解析 seria 导出的 CSV 波形文件
- --self-test                  运行内置合成帧单元测试（零硬件依赖）
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import struct
import sys
import time
import urllib.error
import urllib.request
from dataclasses import dataclass
from typing import Dict, List, Optional, Sequence, Tuple

FRAME_HEAD = b"\xAA\x55"
SELFTEST_FRAME_LEN = 110
CALIPER_FRAME_LEN = 114

# struct 格式（不含帧头 2B 和末尾 crc16 2B）
SELFTEST_PAYLOAD_FMT = "<IHHHIIII20f"
CALIPER_PAYLOAD_FMT = "<IH26f"

SELFTEST_FIELDS = [
    "t_ms", "online_bits", "dm_err_packed", "unknown_bus_id",
    "can1_rx_cnt", "can2_rx_cnt", "can3_rx_cnt", "rc_rx_cnt",
    "yaw_raw_rad", "yaw_omega", "pitch_raw_rad", "pitch_rel_rad",
    "dial_raw_rad", "dial_omega", "w_lf_omega", "w_lb_omega",
    "w_rb_omega", "w_rf_omega", "fric_l_omega", "fric_r_omega",
    "rc_sw", "rc_ch3", "rc_ch2", "rc_ch0", "rc_ch1", "rc_wheel",
    "max_temp", "imu_temp",
]

CALIPER_FIELDS = [
    "t_ms", "status_bits",
    "yaw_ref", "yaw_fb", "yaw_omega", "yaw_torque",
    "pitch_ref", "pitch_fb", "pitch_omega", "pitch_torque",
    "imu_roll", "imu_pitch", "imu_yaw", "imu_temp",
    "vx_cmd", "vy_cmd", "omega_cmd", "power_budget",
    "chassis_cur_sum", "fric_ref", "fric_l_omega", "fric_r_omega",
    "dial_torque", "max_temp", "chassis_est_power", "yaw_est_power",
    "ref_buffer_j", "dial_est_power",
]

# SelftestOnlineBit
ST_LF_OK = 1 << 0
ST_LB_OK = 1 << 1
ST_RB_OK = 1 << 2
ST_RF_OK = 1 << 3
ST_DIAL_OK = 1 << 4
ST_YAW_OK = 1 << 5
ST_PITCH_OK = 1 << 6
ST_FRIC_L_OK = 1 << 7
ST_FRIC_R_OK = 1 << 8
ST_RC_OK = 1 << 9
ST_IMU_OK = 1 << 10
ST_REF_OK = 1 << 11
ST_DM_ERR = 1 << 12
ST_CAN_UNK = 1 << 13
ST_TEMP_WARN = 1 << 14
ST_ALL_REQ_OK = 1 << 15

# DebugStatusBit (caliper.hex)
CP_ACTIVE = 1 << 0
CP_ESTOP = 1 << 1
CP_RC_OK = 1 << 2
CP_REF_OK = 1 << 3
CP_IMU_OK = 1 << 4
CP_YAW_OK = 1 << 5
CP_PITCH_OK = 1 << 6
CP_DIAL_OK = 1 << 7
CP_CHASSIS_OK = 1 << 8
CP_FRIC_OK = 1 << 9
CP_FRIC_RDY = 1 << 10
CP_DIAL_JAM = 1 << 11
CP_PWR_CHASSIS = 1 << 12
CP_PWR_GIMBAL = 1 << 13
CP_PWR_SHOOT = 1 << 14
CP_TEMP_WARN = 1 << 15

DM_ERROR_NAMES = {
    0x00: "正常失能",
    0x01: "正常使能",
    0x02: "电机侧未识别",
    0x03: "输出轴未识别",
    0x05: "编码器读取错误(5)",
    0x07: "编码器读取错误(7)",
    0x08: "过压",
    0x09: "欠压",
    0x0A: "过流",
    0x0B: "MOS过温",
    0x0C: "转子/线圈过温",
    0x0D: "通信丢失",
    0x0E: "过载",
}

# 整车预期 CAN 反馈 ID 映射（用于错线交叉定位）
EXPECTED_RX_MAP: Dict[Tuple[int, int], str] = {
    (1, 0x201): "底盘 LF M3508",
    (1, 0x202): "底盘 LB M3508",
    (1, 0x203): "底盘 RB M3508",
    (1, 0x204): "底盘 RF M3508",
    (1, 0x013): "拨弹盘 DM4310",
    (2, 0x011): "云台 Yaw DM4310",
    (3, 0x012): "云台 Pitch DM4310",
    (3, 0x202): "左摩擦轮 M3508",
    (3, 0x201): "右摩擦轮 M3508",
}

MOTORS_SPEC = [
    ("LF", "底盘 LF M3508", "FDCAN1", "0x200", "0x201", "+1", ST_LF_OK, "dji", "w_lf_omega", None, None),
    ("LB", "底盘 LB M3508", "FDCAN1", "0x200", "0x202", "+1", ST_LB_OK, "dji", "w_lb_omega", None, None),
    ("RB", "底盘 RB M3508", "FDCAN1", "0x200", "0x203", "-1", ST_RB_OK, "dji", "w_rb_omega", None, None),
    ("RF", "底盘 RF M3508", "FDCAN1", "0x200", "0x204", "-1", ST_RF_OK, "dji", "w_rf_omega", None, None),
    ("DIAL", "拨弹盘 DM4310", "FDCAN1", "0x003", "0x013", "+1", ST_DIAL_OK, "dm", "dial_omega", "dial_raw_rad", 8),
    ("YAW", "云台 Yaw DM4310", "FDCAN2", "0x001", "0x011", "+1", ST_YAW_OK, "dm", "yaw_omega", "yaw_raw_rad", 0),
    ("PITCH", "云台 Pitch DM4310", "FDCAN3", "0x002", "0x012", "-1", ST_PITCH_OK, "dm", "pitch_omega", "pitch_rel_rad", 4),
    ("FRIC_L", "左摩擦轮 M3508", "FDCAN3", "0x200", "0x202", "+1", ST_FRIC_L_OK, "dji", "fric_l_omega", None, None),
    ("FRIC_R", "右摩擦轮 M3508", "FDCAN3", "0x200", "0x201", "-1", ST_FRIC_R_OK, "dji", "fric_r_omega", None, None),
]

ACTION_CLEAR_DM_FAULT = 0x01
ACTION_CLEAR_UNKNOWN_CAN = 0x02
ACTION_RESET_COUNTERS = 0x03


def crc16_modbus(data: bytes) -> int:
    crc = 0xFFFF
    for b in data:
        crc ^= b
        for _ in range(8):
            if crc & 1:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def build_action_frame(action_id: int, value: float = 0.0) -> bytes:
    raw = struct.pack("<BBBBf", 0xAA, 0x55, 0x02, action_id & 0xFF, float(value))
    crc = crc16_modbus(raw)
    return raw + struct.pack("<H", crc)


def pack_selftest_frame(values: Dict[str, float]) -> bytes:
    packed = struct.pack(SELFTEST_PAYLOAD_FMT, *[values.get(k, 0) for k in SELFTEST_FIELDS])
    body = FRAME_HEAD + packed
    return body + struct.pack("<H", crc16_modbus(body))


def pack_caliper_frame(values: Dict[str, float]) -> bytes:
    packed = struct.pack(CALIPER_PAYLOAD_FMT, *[values.get(k, 0) for k in CALIPER_FIELDS])
    body = FRAME_HEAD + packed
    return body + struct.pack("<H", crc16_modbus(body))


def decode_frame(raw: bytes, mode: str) -> Optional[Dict[str, float]]:
    if len(raw) < 4 or raw[:2] != FRAME_HEAD:
        return None
    expected_crc = struct.unpack_from("<H", raw, len(raw) - 2)[0]
    if crc16_modbus(raw[:-2]) != expected_crc:
        return None
    if mode == "selftest" and len(raw) == SELFTEST_FRAME_LEN:
        vals = struct.unpack_from(SELFTEST_PAYLOAD_FMT, raw, 2)
        return dict(zip(SELFTEST_FIELDS, vals))
    if mode == "caliper" and len(raw) == CALIPER_FRAME_LEN:
        vals = struct.unpack_from(CALIPER_PAYLOAD_FMT, raw, 2)
        return dict(zip(CALIPER_FIELDS, vals))
    return None


@dataclass
class ParseStats:
    mode: str
    frames: List[Dict[str, float]]
    crc_errors: int = 0
    dropped_bytes: int = 0


def parse_stream(data: bytes, mode: str = "auto") -> ParseStats:
    chosen = mode
    idx = 0
    n = len(data)
    frames: List[Dict[str, float]] = []
    crc_errors = 0
    dropped = 0

    while idx + 4 <= n:
        if data[idx:idx + 2] != FRAME_HEAD:
            idx += 1
            dropped += 1
            continue

        candidates = (
            [("selftest", SELFTEST_FRAME_LEN), ("caliper", CALIPER_FRAME_LEN)]
            if chosen == "auto"
            else [(chosen, SELFTEST_FRAME_LEN if chosen == "selftest" else CALIPER_FRAME_LEN)]
        )
        matched = False
        for cand_mode, flen in candidates:
            if idx + flen <= n:
                parsed = decode_frame(data[idx:idx + flen], cand_mode)
                if parsed is not None:
                    chosen = cand_mode
                    frames.append(parsed)
                    idx += flen
                    matched = True
                    break
        if not matched:
            min_len = SELFTEST_FRAME_LEN if chosen == "selftest" else (CALIPER_FRAME_LEN if chosen == "caliper" else min(SELFTEST_FRAME_LEN, CALIPER_FRAME_LEN))
            if idx + min_len > n:
                break
            crc_errors += 1
            idx += 1

    return ParseStats(mode=chosen if frames else mode, frames=frames, crc_errors=crc_errors, dropped_bytes=dropped)


def load_hex_file(path: str) -> bytes:
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        text = f.read()
    # 移除 0x 前缀与非十六进制分隔符
    cleaned = re.sub(r"0[xX]", " ", text)
    hex_tokens = re.findall(r"[0-9A-Fa-f]{2}", cleaned)
    return bytes(int(tok, 16) for tok in hex_tokens)


def load_csv_file(path: str, mode: str = "auto") -> ParseStats:
    frames: List[Dict[str, float]] = []
    with open(path, "r", encoding="utf-8-sig", newline="") as f:
        reader = csv.DictReader(f)
        headers = set(reader.fieldnames or [])
        chosen = mode
        if chosen == "auto":
            if "online_bits" in headers and "unknown_bus_id" in headers:
                chosen = "selftest"
            elif "status_bits" in headers and "yaw_fb" in headers:
                chosen = "caliper"
            else:
                raise ValueError(f"无法从 CSV 表头识别协议模式: {sorted(headers)}")
        int_fields = {"t_ms", "online_bits", "dm_err_packed", "unknown_bus_id", "can1_rx_cnt", "can2_rx_cnt", "can3_rx_cnt", "rc_rx_cnt", "status_bits"}
        for row in reader:
            item: Dict[str, float] = {}
            for k, v in row.items():
                if v is None or v == "":
                    continue
                if k in int_fields:
                    item[k] = int(round(float(v)))
                else:
                    try:
                        item[k] = float(v)
                    except ValueError:
                        pass
            if item:
                frames.append(item)
    return ParseStats(mode=chosen, frames=frames)


def capture_serial(port: str, baud: int, duration: float, send_actions: Sequence[int] = ()) -> bytes:
    try:
        import serial  # type: ignore
    except ImportError as exc:
        raise RuntimeError("未安装 pyserial，请先执行: pip install pyserial") from exc

    buf = bytearray()
    with serial.Serial(port=port, baudrate=baud, timeout=0.05) as ser:
        ser.reset_input_buffer()
        for aid in send_actions:
            ser.write(build_action_frame(aid))
            ser.flush()
            time.sleep(0.05)
        deadline = time.monotonic() + max(duration, 0.2)
        while time.monotonic() < deadline:
            chunk = ser.read(4096)
            if chunk:
                buf.extend(chunk)
    return bytes(buf)


def fetch_seria_api(base_url: str, duration: float) -> Tuple[str, ParseStats]:
    base = base_url.rstrip("/")
    endpoints = ["/api/v1/snapshot", "/api/v1/telemetry", "/api/v1/state", "/api/v1/status"]
    last_err = ""
    frames: List[Dict[str, float]] = []
    deadline = time.monotonic() + max(duration, 0.3)

    while time.monotonic() < deadline:
        fetched = None
        for ep in endpoints:
            url = base + ep
            try:
                with urllib.request.urlopen(url, timeout=1.0) as resp:
                    if resp.status == 200:
                        fetched = json.loads(resp.read().decode("utf-8", errors="replace"))
                        break
            except (urllib.error.URLError, TimeoutError, json.JSONDecodeError) as exc:
                last_err = f"{url}: {exc}"
        if fetched is None:
            if not frames:
                raise RuntimeError(
                    f"无法连接 seria External API ({base})：{last_err}\n"
                    "请确认 seria 已打开且开启 External API（或改用 --port / --hex-file / --csv-file）"
                )
            break
        # 兼容 channels 数组或命名字典
        ch = fetched.get("channels") or fetched.get("latest") or fetched.get("values")
        if isinstance(ch, dict):
            frames.append({k: float(v) for k, v in ch.items() if isinstance(v, (int, float))})
        elif isinstance(ch, list) and len(ch) == len(SELFTEST_FIELDS):
            item = {}
            for k, v in zip(SELFTEST_FIELDS, ch):
                item[k] = float(v)
            frames.append(item)
        time.sleep(0.05)

    if not frames:
        raise RuntimeError(f"seria API 返回格式不包含可用通道数据: {base}")
    mode = "selftest" if ("online_bits" in frames[-1] or "unknown_bus_id" in frames[-1]) else "caliper"
    return mode, ParseStats(mode=mode, frames=frames)


def decode_unknown_can(encoded: int) -> Tuple[int, int, str]:
    if encoded <= 0:
        return 0, 0, ""
    bus = encoded // 10000
    std_id = encoded % 10000
    matches = [f"FDCAN{b} ({name})" for (b, sid), name in EXPECTED_RX_MAP.items() if sid == std_id and b != bus]
    if matches:
        hint = "疑似错插总线！此 ID 正常属于: " + " / ".join(matches)
    else:
        hint = "未在整车 ID 表中定义（请检查电调/DM4310 ID 配置或是否存在其他节点）"
    return bus, std_id, hint


def diagnose_selftest(stats: ParseStats, require_referee: bool = False) -> Tuple[int, str]:
    lines: List[str] = []
    if not stats.frames:
        return 2, "FAIL: 未解析到任何有效 selftest (110 B) 遥测帧。请检查串口号、波特率 115200 及是否已烧写 bringup_selftest.hex。"

    last = stats.frames[-1]
    t0 = int(stats.frames[0].get("t_ms", 0))
    t1 = int(last.get("t_ms", 0))
    dt_s = max((t1 - t0) / 1000.0, 0.0)
    hz = ((len(stats.frames) - 1) / dt_s) if (len(stats.frames) > 1 and dt_s > 0.0) else 0.0
    mono_ok = all(int(b.get("t_ms", 0)) >= int(a.get("t_ms", 0)) for a, b in zip(stats.frames, stats.frames[1:]))

    bits = int(last.get("online_bits", 0))
    dm_err_packed = int(last.get("dm_err_packed", 0))
    unk_val = int(last.get("unknown_bus_id", 0))
    c1_delta = int(last.get("can1_rx_cnt", 0)) - int(stats.frames[0].get("can1_rx_cnt", 0))
    c2_delta = int(last.get("can2_rx_cnt", 0)) - int(stats.frames[0].get("can2_rx_cnt", 0))
    c3_delta = int(last.get("can3_rx_cnt", 0)) - int(stats.frames[0].get("can3_rx_cnt", 0))
    rc_delta = int(last.get("rc_rx_cnt", 0)) - int(stats.frames[0].get("rc_rx_cnt", 0))

    lines.append("=== 2027 重装工程 — 零力矩全车在线/连线自检报告 (selftest 110B) ===")
    lines.append(f"[链路] 有效帧={len(stats.frames)}  速率≈{hz:.1f} Hz  CRC错={stats.crc_errors}  丢弃字节={stats.dropped_bytes}  时间戳单调={'PASS' if mono_ok else 'FAIL'}")
    lines.append(
        f"[总线增量] FDCAN1=+{c1_delta}  FDCAN2=+{c2_delta}  FDCAN3=+{c3_delta}  DT7=+{rc_delta}"
    )

    lines.append("\n[9 电机逐台检测]")
    lines.append(f"{'代号':<7} {'名称':<16} {'总线':<7} {'TX/RX':<12} {'方向':<4} {'在线':<6} {'状态/错误码':<18} {'角度(rad)':<11} {'角速度(rad/s)'}")
    lines.append("-" * 102)
    fatal_failures: List[str] = []
    warnings: List[str] = []

    for code, name, bus, tx_id, rx_id, dirc, bit, kind, w_key, a_key, err_shift in MOTORS_SPEC:
        online = bool(bits & bit)
        if not online:
            fatal_failures.append(f"{name} 离线 ({bus} {rx_id})")
        err_str = "OK"
        if kind == "dm" and err_shift is not None:
            ec = (dm_err_packed >> err_shift) & 0x0F
            if online:
                err_str = f"0x{ec:02X} {DM_ERROR_NAMES.get(ec, '未知错误')}"
                if ec >= 0x02:
                    fatal_failures.append(f"{name} 故障: {err_str}")
            else:
                err_str = "离线/无响应"
        elif not online:
            err_str = "离线/无响应"
        ang_str = f"{float(last.get(a_key, 0.0)):+.4f}" if a_key else "-"
        omg_val = float(last.get(w_key, 0.0))
        lines.append(f"{code:<7} {name:<16} {bus:<7} {tx_id}/{rx_id:<6} {dirc:<4} {'PASS' if online else 'FAIL':<6} {err_str:<18} {ang_str:<11} {omg_val:+.3f}")

    if unk_val > 0 or (bits & ST_CAN_UNK):
        ubus, usid, hint = decode_unknown_can(unk_val)
        msg = f"检测到异常/错线 CAN ID: FDCAN{ubus} 0x{usid:03X} ({hint})"
        fatal_failures.append(msg)
        lines.append(f"\n[错线诊断] FAIL — {msg}")
    else:
        lines.append("\n[错线诊断] PASS — 3 路 FDCAN 未检测到异常/未定义 ID")

    # Yaw 零位辅助
    if bits & ST_YAW_OK:
        yaw_raw = float(last.get("yaw_raw_rad", 0.0))
        lines.append(
            f"[Yaw 零位辅助] 当前原始角 = {yaw_raw:+.4f} rad ({math.degrees(yaw_raw):+.2f}°)"
            f"  → 若云台已对准正前方，可写入 gimbal_yaw.zero_angle = {yaw_raw:.4f}f"
        )

    # DT7 / IMU / 裁判 / 温度
    rc_ok = bool(bits & ST_RC_OK)
    imu_ok = bool(bits & ST_IMU_OK)
    ref_ok = bool(bits & ST_REF_OK)
    rc_sw = int(round(float(last.get("rc_sw", 0.0))))
    sw2, sw1 = rc_sw // 10, rc_sw % 10
    sticks = {
        "ch3": float(last.get("rc_ch3", 0.0)),
        "ch2": float(last.get("rc_ch2", 0.0)),
        "ch0": float(last.get("rc_ch0", 0.0)),
        "ch1": float(last.get("rc_ch1", 0.0)),
        "wheel": float(last.get("rc_wheel", 0.0)),
    }
    off_center = [f"{k}={v:.0f}" for k, v in sticks.items() if abs(v) > 20.0]
    max_temp = float(last.get("max_temp", 0.0))
    imu_temp = float(last.get("imu_temp", 0.0))

    lines.append("\n[传感器与安全门控]")
    lines.append(f"  DT7 遥控器 : {'PASS' if rc_ok else 'FAIL'}  (SW2={sw2}, SW1={sw1}, 帧增量=+{rc_delta})")
    if not rc_ok:
        fatal_failures.append("DT7 遥控器离线 (UART5)")
    else:
        if sw2 != 2:
            warnings.append(f"DT7 SW2={sw2} 不在下位安全档(2)")
        if off_center:
            warnings.append("DT7 摇杆/拨轮未回中: " + ", ".join(off_center))
    lines.append(f"  BMI088 IMU : {'PASS' if imu_ok else 'WARN'}  (温度={imu_temp:.1f} °C)")
    if not imu_ok:
        warnings.append("BMI088 未在线（若控制板未固连且不启用 IMU 补偿可忽略）")
    lines.append(f"  裁判系统   : {'PASS' if ref_ok else ('FAIL' if require_referee else 'INFO(可选)')}")
    if require_referee and not ref_ok:
        fatal_failures.append("裁判系统离线 (USART1)")
    lines.append(f"  电机最高温 : {max_temp:.1f} °C  ({'WARN' if (bits & ST_TEMP_WARN) else 'PASS'})")
    if bits & ST_TEMP_WARN:
        warnings.append(f"存在电机温度 >= 65 °C ({max_temp:.1f} °C)")
    if not mono_ok:
        fatal_failures.append("时间戳非单调递增")

    lines.append("\n[汇总]")
    if fatal_failures:
        lines.append("结论: FAIL")
        for f in fatal_failures:
            lines.append(f"  ✗ {f}")
    else:
        lines.append("结论: PASS — 9/9 电机、DT7 与 3 路 FDCAN 拓扑均正常")
    for w in warnings:
        lines.append(f"  ! {w}")

    return (1 if fatal_failures else 0), "\n".join(lines)


def diagnose_caliper(stats: ParseStats, require_referee: bool = False) -> Tuple[int, str]:
    lines: List[str] = []
    if not stats.frames:
        return 2, "FAIL: 未解析到任何有效 caliper (114 B) 遥测帧。"

    last = stats.frames[-1]
    t0 = int(stats.frames[0].get("t_ms", 0))
    t1 = int(last.get("t_ms", 0))
    dt_s = max((t1 - t0) / 1000.0, 0.0)
    hz = ((len(stats.frames) - 1) / dt_s) if (len(stats.frames) > 1 and dt_s > 0.0) else 0.0
    sb = int(last.get("status_bits", 0))

    lines.append("=== 2027 重装工程 — 整车固件在线自检报告 (caliper 114B) ===")
    lines.append(f"[链路] 有效帧={len(stats.frames)}  速率≈{hz:.1f} Hz  CRC错={stats.crc_errors}  丢弃字节={stats.dropped_bytes}")
    lines.append("[提示] 当前为整车聚合状态位模式，若需定位单个底盘轮/摩擦轮或错线 CAN ID，请烧写 bringup_selftest.hex。")

    items = [
        ("DT7 遥控器", bool(sb & CP_RC_OK), True),
        ("Yaw DM4310 (FDCAN2 0x11)", bool(sb & CP_YAW_OK), True),
        ("Pitch DM4310 (FDCAN3 0x12)", bool(sb & CP_PITCH_OK), True),
        ("拨弹盘 DM4310 (FDCAN1 0x13)", bool(sb & CP_DIAL_OK), True),
        ("底盘 4×M3508 聚合 (FDCAN1)", bool(sb & CP_CHASSIS_OK), True),
        ("双摩擦轮 M3508 聚合 (FDCAN3)", bool(sb & CP_FRIC_OK), True),
        ("BMI088 IMU (SPI2)", bool(sb & CP_IMU_OK), False),
        ("裁判系统 (USART1)", bool(sb & CP_REF_OK), require_referee),
    ]
    fails: List[str] = []
    for label, ok, req in items:
        tag = "PASS" if ok else ("FAIL" if req else "INFO")
        lines.append(f"  {label:<32}: {tag}")
        if req and not ok:
            fails.append(f"{label} 离线")

    if sb & CP_ESTOP:
        lines.append("  [状态] ESTOP 全局急停锁存中")
    if sb & CP_DIAL_JAM:
        fails.append("拨弹盘处于卡弹锁止/退弹态")
    if sb & CP_TEMP_WARN:
        lines.append(f"  [警告] 电机最高温 {float(last.get('max_temp', 0.0)):.1f} °C 触发降额告警")
    else:
        lines.append(f"  电机最高温: {float(last.get('max_temp', 0.0)):.1f} °C")

    lines.append("\n结论: " + ("FAIL — " + "; ".join(fails) if fails else "PASS"))
    return (1 if fails else 0), "\n".join(lines)


def run_interactive_hand_spin(port: str, baud: int) -> int:
    steps = [
        ("LF", "底盘左前轮 (LF 0x201)", "w_lf_omega", "向前滚动"),
        ("LB", "底盘左后轮 (LB 0x202)", "w_lb_omega", "向前滚动"),
        ("RB", "底盘右后轮 (RB 0x203)", "w_rb_omega", "向前滚动"),
        ("RF", "底盘右前轮 (RF 0x204)", "w_rf_omega", "向前滚动"),
        ("FRIC_L", "左摩擦轮 (0x202)", "fric_l_omega", "向枪口前出弹方向"),
        ("FRIC_R", "右摩擦轮 (0x201)", "fric_r_omega", "向枪口前出弹方向"),
        ("YAW", "云台 Yaw (0x11)", "yaw_omega", "逆时针向左转"),
        ("DIAL", "拨弹盘 (0x13)", "dial_omega", "正向拨弹"),
    ]
    print("=== 交互式零力矩手转方向校验 (请确认已烧写 bringup_selftest.hex 且零力矩) ===")
    all_keys = ["w_lf_omega", "w_lb_omega", "w_rb_omega", "w_rf_omega", "fric_l_omega", "fric_r_omega", "yaw_omega", "dial_omega"]
    ok_all = True
    for code, desc, target_key, motion in steps:
        input(f"\n请用手沿【{motion}】方向拨动 {desc}，然后按回车开始 2.5s 采样...")
        raw = capture_serial(port, baud, 2.5)
        st = parse_stream(raw, "selftest")
        if not st.frames:
            print(f"  [FAIL] 未收到 {code} 遥测帧")
            ok_all = False
            continue
        peaks = {k: max((abs(float(fr.get(k, 0.0))) for fr in st.frames), default=0.0) for k in all_keys}
        best_k = max(peaks, key=peaks.get)
        best_v = peaks[best_k]
        if best_v < 0.2:
            print(f"  [WARN] 未检测到明显转动 (最大峰值 {best_v:.2f} rad/s)")
            ok_all = False
        elif best_k != target_key:
            print(f"  [FAIL] ID/线序错位！预期 {target_key} 转动，实际 {best_k} 峰值最大 ({best_v:.2f} rad/s)")
            ok_all = False
        else:
            print(f"  [PASS] {desc} 通道匹配正确 (峰值 {best_v:.2f} rad/s)")
    return 0 if ok_all else 1


def run_self_test() -> int:
    # 1. CRC 向量校验
    assert build_action_frame(1).hex().upper() == "AA55020100000000F32B"
    assert build_action_frame(2).hex().upper() == "AA55020200000000B72B"
    assert build_action_frame(3).hex().upper() == "AA550203000000008AEB"

    all_ok_bits = (
        ST_LF_OK | ST_LB_OK | ST_RB_OK | ST_RF_OK | ST_DIAL_OK
        | ST_YAW_OK | ST_PITCH_OK | ST_FRIC_L_OK | ST_FRIC_R_OK
        | ST_RC_OK | ST_IMU_OK | ST_ALL_REQ_OK
    )

    # 2. Selftest 全通场景
    f0 = {
        "t_ms": 1000, "online_bits": all_ok_bits, "dm_err_packed": 0, "unknown_bus_id": 0,
        "can1_rx_cnt": 100, "can2_rx_cnt": 20, "can3_rx_cnt": 60, "rc_rx_cnt": 10,
        "yaw_raw_rad": 0.1234, "pitch_raw_rad": 2.8410, "pitch_rel_rad": 0.0,
        "rc_sw": 22.0, "max_temp": 34.5, "imu_temp": 38.0,
    }
    f1 = dict(f0, t_ms=1020, can1_rx_cnt=120, can2_rx_cnt=22, can3_rx_cnt=66, rc_rx_cnt=12)
    b_ok = pack_selftest_frame(f0) + pack_selftest_frame(f1)
    assert len(pack_selftest_frame(f0)) == SELFTEST_FRAME_LEN
    st_ok = parse_stream(b"\x00\xFF" + b_ok, "auto")
    assert st_ok.mode == "selftest" and len(st_ok.frames) == 2 and st_ok.crc_errors == 0
    rc, report = diagnose_selftest(st_ok)
    assert rc == 0 and "PASS" in report and "zero_angle = 0.1234f" in report

    # 3. 单轮掉线场景
    f_miss = dict(f0, online_bits=all_ok_bits & ~ST_RB_OK & ~ST_ALL_REQ_OK)
    rc, report = diagnose_selftest(parse_stream(pack_selftest_frame(f_miss), "selftest"))
    assert rc == 1 and "底盘 RB M3508 离线" in report

    # 4. 错线 CAN ID 场景（Pitch 0x012 错插到 FDCAN2 -> 20018）
    f_unk = dict(f0, online_bits=(all_ok_bits & ~ST_PITCH_OK & ~ST_ALL_REQ_OK) | ST_CAN_UNK, unknown_bus_id=20018)
    rc, report = diagnose_selftest(parse_stream(pack_selftest_frame(f_unk), "selftest"))
    assert rc == 1 and "FDCAN2 0x012" in report and "FDCAN3 (云台 Pitch DM4310)" in report

    # 5. DM4310 过压故障码场景（Yaw error=0x08）
    f_err = dict(f0, online_bits=(all_ok_bits & ~ST_ALL_REQ_OK) | ST_DM_ERR, dm_err_packed=0x008)
    rc, report = diagnose_selftest(parse_stream(pack_selftest_frame(f_err), "selftest"))
    assert rc == 1 and "0x08 过压" in report

    # 6. Caliper 114B 模式兼容场景
    c_bits = CP_RC_OK | CP_YAW_OK | CP_PITCH_OK | CP_DIAL_OK | CP_CHASSIS_OK | CP_FRIC_OK | CP_IMU_OK
    c0 = {"t_ms": 500, "status_bits": c_bits, "max_temp": 36.0}
    c1 = {"t_ms": 520, "status_bits": c_bits, "max_temp": 36.5}
    b_cp = pack_caliper_frame(c0) + pack_caliper_frame(c1)
    assert len(pack_caliper_frame(c0)) == CALIPER_FRAME_LEN
    st_cp = parse_stream(b_cp, "auto")
    assert st_cp.mode == "caliper" and len(st_cp.frames) == 2
    rc, report = diagnose_caliper(st_cp)
    assert rc == 0 and "PASS" in report

    print("wiring_self_check.py --self-test: ALL PASSED (6/6)")
    return 0


def main() -> int:
    parser = argparse.ArgumentParser(description="2027 重装工程在线/连线自检脚本 (支持 110B selftest / 114B caliper)")
    src = parser.add_mutually_exclusive_group()
    src.add_argument("--port", help="直连串口设备，例如 COM8 或 /dev/ttyACM0")
    src.add_argument("--seria-url", help="轮询 seria External API 地址，例如 http://127.0.0.1:17420")
    src.add_argument("--raw-file", help="解析二进制原始抓包文件")
    src.add_argument("--hex-file", help="解析十六进制文本抓包文件")
    src.add_argument("--csv-file", help="解析 seria 导出的 CSV 波形文件")
    src.add_argument("--self-test", action="store_true", help="运行内置合成帧单元测试")

    parser.add_argument("--baud", type=int, default=115200, help="串口波特率 (默认 115200)")
    parser.add_argument("--duration", type=float, default=2.0, help="采集时长 (秒，默认 2.0)")
    parser.add_argument("--mode", choices=["auto", "selftest", "caliper"], default="auto", help="协议模式")
    parser.add_argument("--require-referee", action="store_true", help="将裁判系统离线视为 FAIL")
    parser.add_argument("--clear-dm-fault", action="store_true", help="串口模式下先发送单次 DM4310 清错指令 (0xFB)")
    parser.add_argument("--clear-unknown", action="store_true", help="串口模式下先清除错线 ID 锁存")
    parser.add_argument("--reset-counters", action="store_true", help="串口模式下先归零帧计数器")
    parser.add_argument("--interactive", action="store_true", help="串口模式下启动交互式手转方向校验")

    args = parser.parse_args()
    if args.self_test:
        return run_self_test()

    if args.interactive:
        if not args.port:
            parser.error("--interactive 需要配合 --port 使用")
        return run_interactive_hand_spin(args.port, args.baud)

    try:
        if args.port:
            actions: List[int] = []
            if args.clear_dm_fault:
                actions.append(ACTION_CLEAR_DM_FAULT)
            if args.clear_unknown:
                actions.append(ACTION_CLEAR_UNKNOWN_CAN)
            if args.reset_counters:
                actions.append(ACTION_RESET_COUNTERS)
            raw = capture_serial(args.port, args.baud, args.duration, actions)
            stats = parse_stream(raw, args.mode)
        elif args.seria_url:
            _, stats = fetch_seria_api(args.seria_url, args.duration)
        elif args.raw_file:
            with open(args.raw_file, "rb") as f:
                stats = parse_stream(f.read(), args.mode)
        elif args.hex_file:
            stats = parse_stream(load_hex_file(args.hex_file), args.mode)
        elif args.csv_file:
            stats = load_csv_file(args.csv_file, args.mode)
        else:
            parser.print_help()
            return 2
    except Exception as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2

    if stats.mode == "caliper":
        code, report = diagnose_caliper(stats, args.require_referee)
    else:
        code, report = diagnose_selftest(stats, args.require_referee)
    print(report)
    return code


if __name__ == "__main__":
    raise SystemExit(main())
