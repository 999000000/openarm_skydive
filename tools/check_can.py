#!/usr/bin/env python3
"""OpenArm 按 CAN 接口进行只读体检：默认以 100 Hz 检查 can0 5 秒，保存文本和 JSON 报告。

右臂：--can can0；左臂：--can can1。标签按此约定显示，请核对实际USB接口编号。

只发送 0x7FF / 0xCC 状态查询，不使能、不失能、不清错、不回零。
检测到 ros2_control_node 时自动改为被动监听，避免干扰正在运行的控制。
--tune 为单独的电脑端 CAN 采样点测试，不修改电机参数。
"""

import argparse
from collections import Counter
from datetime import datetime
import errno
import json
import math
from pathlib import Path
import select
import socket
import struct
import subprocess
import sys
import time
from zoneinfo import ZoneInfo


STATUS_NAMES = {
    0x0: "已失能", 0x1: "已使能", 0x8: "过压", 0x9: "欠压",
    0xA: "过流", 0xB: "MOS过温", 0xC: "线圈过温",
    0xD: "通信丢失", 0xE: "过载",
}
CAN_ERR_FLAG = 0x20000000
SO_RXQ_OVFL = getattr(socket, "SO_RXQ_OVFL", 40)
MOTOR_FAULT_HELP = {
    0x8: ("OVERVOLTAGE", "驱动器报告供电电压高于其设定阈值",
          ["核对电源输出与该电机额定电压", "检查电源板和制动回馈造成的电压上升"]),
    0x9: ("UNDERVOLTAGE", "驱动器报告供电电压低于其设定阈值",
          ["测量电机端实际供电，检查上电或运动时是否压降", "检查电源容量、电源小板、接头和线缆接触"]),
    0xA: ("OVERCURRENT", "驱动器报告过流",
          ["停止运动，检查堵转、机械干涉或夹爪夹死", "核对控制增益、目标跳变和负载；不要反复清错强行驱动"]),
    0xB: ("MOS_OVERHEAT", "驱动板MOS温度超过其设定阈值",
          ["停止运动并冷却，检查驱动板散热", "检查是否长时间保持较大力矩"]),
    0xC: ("COIL_OVERHEAT", "电机线圈温度超过其设定阈值",
          ["停止运动并冷却，检查电机散热和负载", "检查持续堵转或长期大电流保持"]),
    0xD: ("COMMUNICATION_LOST", "电机报告控制通信超时",
          ["检查控制指令是否连续发送、进程是否退出或阻塞", "结合总线错误、反馈间隔检查线束和通信时序；核对超时参数"]),
    0xE: ("OVERLOAD", "电机报告过载",
          ["检查机械卡滞、负载和运动阻力", "核对增益、加速度及持续力矩需求"]),
}
CAN_FAULT_HELP = {
    "位错误": ("CAN_BIT_ERROR", "控制器检测到报文位异常",
            ["核对通信时序、终端及线束接触", "结合原始帧判断收发方向，并检查电气干扰"]),
    "无法发送显性位": ("CAN_BIT0_ERROR", "发送显性位时总线读回不符",
                   ["检查CAN线开路、短路、接触和收发器", "核对供电与通信时序"]),
    "无法发送隐性位": ("CAN_BIT1_ERROR", "发送隐性位时总线读回不符",
                   ["检查总线是否被异常拉低或存在接线问题", "核对收发器、终端与时序"]),
    "CAN协议过载": ("CAN_OVERLOAD", "控制器报告CAN协议过载",
                  ["检查设备处理能力、总线负载及并发通信程序"]),
    "收发器错误": ("CAN_TRANSCEIVER_ERROR", "驱动报告CAN收发器状态异常",
                 ["检查CAN_H/CAN_L接线、短路和供电", "结合原始错误帧核对适配器驱动手册"]),
    "总线重启": ("CAN_RESTARTED", "检测到接口从总线故障中重启恢复",
               ["检查重启前的错误和供电/USB掉线情况", "恢复事件不能证明原故障已经排除"]),
    "位填充错误": ("CAN_STUFF_ERROR", "收到不符合CAN位填充规则的报文",
               ["检查终端电阻、接头、线缆长度与干扰", "核对仲裁/数据波特率、采样点和SJW；单凭此错误不能认定电机损坏"]),
    "帧格式错误": ("CAN_FORM_ERROR", "CAN报文固定格式位异常",
               ["核对CAN/CAN FD模式和时序", "检查接线、终端与信号干扰"]),
    "无ACK": ("CAN_ACK_ERROR", "发送帧没有收到其他节点的有效确认",
            ["检查电机是否上电、适配器是否接到了正确机械臂", "检查CAN_H/CAN_L、终端电阻和波特率；ACK不能证明指定电机已经响应"]),
    "BUS-OFF": ("CAN_BUS_OFF", "CAN控制器因错误累积退出总线",
              ["先排查供电、线束、终端和时序", "修复原因后再重新启用接口，不要依靠反复重启掩盖故障"]),
    "ERROR-PASSIVE": ("CAN_ERROR_PASSIVE", "CAN错误计数达到错误被动状态",
                     ["结合TX/RX计数及错误帧排查供电、终端和时序", "降低额外通信负载并检查USB连接"]),
    "ERROR-WARNING": ("CAN_ERROR_WARNING", "CAN错误计数达到警告水平",
                     ["检查新增错误是否持续增长", "核对线束接触、终端、电源与CAN FD时序"]),
    "收发缓冲溢出": ("CAN_BUFFER_OVERFLOW", "驱动报告CAN收发缓冲区溢出",
                   ["检查主机负载和USB带宽", "检查查询频率、并发控制程序及驱动"]),
    "发送超时": ("CAN_TX_TIMEOUT", "CAN发送未在预期时间内完成",
              ["检查接口状态和总线错误", "检查USB适配器、连接和驱动"]),
}
ERRNO_HELP = {
    errno.ENETDOWN: ("接口未启用或已掉线", ["检查接口UP状态和USB连接"]),
    errno.ENODEV: ("CAN设备不存在或已拔出", ["检查USB设备与接口名称"]),
    errno.ENOBUFS: ("发送队列已满", ["检查无ACK、BUS-OFF及其他总线错误", "停止多余通信程序并检查查询频率"]),
    errno.EAGAIN: ("暂时没有可用发送缓冲", ["检查总线阻塞和主机负载"]),
    errno.EPERM: ("当前用户没有所需权限", ["检查CAN原始socket权限或以具有权限的用户运行"]),
    errno.EACCES: ("访问被拒绝", ["检查设备与CAN原始socket权限"]),
}
PROTOCOL_LOCATIONS = {0x00: "未指定", 0x03: "帧起始", 0x0A: "数据段", 0x08: "CRC序列",
                      0x18: "CRC分隔位", 0x19: "ACK槽", 0x1B: "ACK分隔位", 0x1A: "帧结束"}


def arm_label(interface):
    return {"can0": "右臂", "can1": "左臂"}.get(interface, "机械臂")


def detailed_findings(report):
    findings = []
    for label, count in report["error_events"].items():
        if label == "总线错误" and len(report["error_events"]) > 1:
            continue  # A protocol-specific finding explains the same kernel error frame.
        code, meaning, suggestions = CAN_FAULT_HELP.get(
            label, ("CAN_ERROR", label, ["结合原始错误帧、接口状态和TX/RX计数排查；不能仅凭该项确定硬件损坏"]))
        if "errno=" in label:
            try:
                number = int(label.split("errno=", 1)[1].rstrip(")"))
                meaning, suggestions = ERRNO_HELP.get(number, ("系统发送错误", ["检查接口、USB连接和驱动"]))
                code = errno.errorcode.get(number, f"ERRNO_{number}")
            except ValueError:
                pass
        findings.append({"code": code, "scope": report["interface"], "observation": f"{label}，计数={count}",
                         "meaning": meaning, "suggestions": suggestions})
    silent = []
    for motor_id, motor in report["motors"].items():
        if not motor["frames"]:
            silent.append(str(motor_id))
        for status in motor["status_codes"]:
            if status in (0, 1):
                continue
            code, meaning, suggestions = MOTOR_FAULT_HELP.get(
                status, ("UNKNOWN_MOTOR_STATUS", "未定义/保留的状态码，不能按已知故障解释",
                         ["核对电机型号与固件协议，保留原始反馈帧，不自动清错"] ))
            sample = motor.get("status_history", {}).get(status, motor.get("status_history", {}).get(str(status), {}))
            findings.append({"code": code, "scope": f"J{motor_id}", "status_hex": f"0x{status:X}",
                             "observation": f"测试期间曾报告{STATUS_NAMES.get(status, '未知状态')}，"
                                            f"当前{'已恢复正常状态' if motor['last_status'] in (0, 1) else '最后一次反馈仍异常'}",
                             "meaning": meaning, "evidence": sample, "suggestions": suggestions})
    if silent:
        findings.append({"code": "NO_MOTOR_FEEDBACK", "scope": "J" + ",J".join(silent),
                         "observation": "测试窗口内未收到这些电机的有效状态帧",
                         "meaning": "未响应不能直接等同电机损坏；被动监听时也可能只是没有已有控制流",
                         "suggestions": ["核对该臂电源、线束和适配器对应关系", "标准发送ID=1～8，反馈ID=0x11～0x18；核对实际配置",
                                         "仅个别无反馈时检查对应分支；被动监听无反馈时退出控制程序后主动查询复测"]})
    return findings


def controller_running():
    for entry in Path("/proc").iterdir():
        if not entry.name.isdigit():
            continue
        try:
            argv = (entry / "cmdline").read_bytes().split(b"\0")
            if any(Path(arg.decode(errors="replace")).name == "ros2_control_node" for arg in argv if arg):
                return True
        except (FileNotFoundError, PermissionError, ProcessLookupError):
            continue
    return False


def interface_info(name):
    result = subprocess.run(
        ["ip", "-details", "-statistics", "-json", "link", "show", name],
        capture_output=True, text=True, check=True,
    )
    return json.loads(result.stdout)[0]


def counter_value(link, direction, key):
    return link.get("stats64", link.get("stats", {})).get(direction, {}).get(key, 0)


def error_labels(can_id, data):
    """Decode Linux CAN error frames; arbitration loss is not a bus fault."""
    labels = []
    for flag, label in ((1, "发送超时"), (0x10, "收发器错误"), (0x20, "无ACK"),
                        (0x40, "BUS-OFF"), (0x80, "总线错误"), (0x100, "总线重启")):
        if can_id & flag:
            labels.append(label)
    if can_id & 4 and len(data) >= 2:
        for mask, label in ((3, "收发缓冲溢出"), (0xC, "ERROR-WARNING"), (0x30, "ERROR-PASSIVE")):
            if data[1] & mask:
                labels.append(label)
    if can_id & 8:
        kind = data[2] if len(data) >= 3 else 0
        protocol = [label for bit, label in ((1, "位错误"), (2, "帧格式错误"), (4, "位填充错误"),
                    (8, "无法发送显性位"), (0x10, "无法发送隐性位"), (0x20, "CAN协议过载")) if kind & bit]
        labels.extend(protocol or ["协议/位错误"])
    return labels


def assess(report):
    problems, warnings = [], []
    communication_problems = []

    def communication_problem(message):
        problems.append(message)
        communication_problems.append(message)

    if report["bus_states"] != ["ERROR-ACTIVE"]:
        communication_problem("总线状态异常：" + " → ".join(report["bus_states"]))
    delta = report["counter_delta"]
    if delta["rx_errors"] or delta["tx_errors"] or report["error_events"]:
        communication_problem("测试期间出现新的 CAN 错误；优先检查接线、终端电阻、供电及通信时序")
    if any(value < 0 for value in delta.values()):
        communication_problem("测试中接口统计被重置，可能发生了接口重启或 USB 重连，请重新测试")
    if delta["rx_dropped"] > 0 or delta["tx_dropped"] > 0 or report["socket_drops"]:
        communication_problem("发生接收/发送队列丢帧，需要检查主机负载、USB 或驱动")
    for motor_id, motor in report["motors"].items():
        prefix = f"J{motor_id}"
        if not motor["frames"]:
            if report.get("mode") == "被动监听":
                warnings.append(f"{prefix} 监听时未见反馈，不能判断是否离线；退出控制程序后主动查询复测")
            else:
                communication_problem(f"{prefix} 无反馈：可能是供电、线束、ID/反馈ID不符；不能据此认定电机损坏")
            continue
        if motor["coverage"] < 0.95 or motor["max_gap_ms"] > 100:
            communication_problem(f"{prefix} 反馈不稳定或超过100 ms未更新")
        abnormal = [code for code in motor["status_codes"] if code not in (0, 1)]
        if abnormal:
            names = "/".join(STATUS_NAMES.get(code, f"未知状态0x{code:X}") for code in abnormal)
            problems.append(f"{prefix} 测试期间报告：{names}")
        if max(motor["max_mos_c"], motor["max_rotor_c"]) >= 75:
            warnings.append(f"{prefix} 温度达到75°C以上，请核对散热和电机过温阈值")
    if report["unmatched_ids"]:
        warnings.append("收到了非标准映射的CAN ID，请核对电机ID/主机ID或其他总线设备")
    if report["late_rounds"] > report["rounds"] * 0.05:
        warnings.append("检查进程多次未达到设定采样频率，建议降低主机负载后复测")
    missing = any(not motor["frames"] for motor in report["motors"].values())
    motor_abnormal = any(code not in (0, 1) for motor in report["motors"].values() for code in motor["status_codes"])
    report["communication_result"] = "FAIL" if communication_problems else "UNKNOWN" if missing else "PASS"
    report["motor_status_result"] = "FAIL" if motor_abnormal else "UNKNOWN" if missing else "PASS"
    report.update(result="FAIL" if problems else "WARN" if warnings else "PASS",
                  problems=problems, warnings=warnings)
    report["findings"] = detailed_findings(report)
    return report


def diagnose(name, rounds, hz, motor_ids, passive=False):
    before = interface_info(name)
    info = before.get("linkinfo", {}).get("info_data", {})
    if "UP" not in before.get("flags", []):
        raise RuntimeError(f"{name} 接口为DOWN，尚未启用")
    if "FD" not in info.get("ctrlmode", []):
        raise RuntimeError(f"{name} 未启用CAN FD；本项目默认仲裁段1Mbps、数据段5Mbps，需与电机一致")
    motors = {i: {"frames": 0, "covered_rounds": 0, "first": None, "last": None,
                  "max_gap": 0.0, "status_codes": set(), "last_status": None,
                  "max_mos_c": 0, "max_rotor_c": 0, "last_raw": None, "status_history": {}} for i in motor_ids}
    events, unmatched = Counter(), Counter()
    bus_states = [info.get("state", "UNKNOWN")]
    socket_drops = late_rounds = 0
    error_frame_count = 0
    error_samples = {}
    period = 1.0 / hz
    started = time.monotonic()
    next_snapshot = started + 0.25
    with socket.socket(socket.PF_CAN, socket.SOCK_RAW, socket.CAN_RAW) as bus:
        bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
        bus.setsockopt(socket.SOL_CAN_RAW, getattr(socket, "CAN_RAW_ERR_FILTER", 2), struct.pack("=I", 0x1FFFFFFF))
        bus.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 262144)
        bus.setsockopt(socket.SOL_SOCKET, SO_RXQ_OVFL, 1)
        bus.bind((name,))
        bus.settimeout(0.2)
        for _ in range(rounds):
            seen = set()
            deadline = time.monotonic() + period
            if not passive:
                for motor_id in motor_ids:
                    payload = bytes([motor_id, 0, 0xCC, 0, 0, 0, 0, 0])
                    try:
                        bus.send(struct.pack("=IBBBB64s", 0x7FF, 8, 5, 0, 0, payload))
                    except OSError as exc:
                        events[f"发送失败(errno={exc.errno})"] += 1
                    time.sleep(0.0004)
            if time.monotonic() >= deadline:
                late_rounds += 1
            while time.monotonic() < deadline:
                ready, _, _ = select.select([bus], [], [], max(0, deadline - time.monotonic()))
                if not ready:
                    break
                frame, ancillary, _, _ = bus.recvmsg(72, socket.CMSG_SPACE(4))
                now = time.monotonic()
                for level, kind, value in ancillary:
                    if level == socket.SOL_SOCKET and kind == SO_RXQ_OVFL and len(value) >= 4:
                        socket_drops = max(socket_drops, struct.unpack_from("=I", value)[0])
                can_id, size = struct.unpack_from("=IB", frame)
                data = frame[8:8 + size]
                if can_id & CAN_ERR_FLAG:
                    error_frame_count += 1
                    events.update(error_labels(can_id, data))
                    key = (can_id, data.hex())
                    if key in error_samples or len(error_samples) < 16:
                        sample = error_samples.setdefault(key, {
                            "can_id": f"0x{can_id:X}", "data_hex": data.hex(), "count": 0,
                            "first_s": round(now - started, 6), "labels": error_labels(can_id, data),
                        })
                        sample["count"] += 1
                        sample["last_s"] = round(now - started, 6)
                        if can_id & 8 and len(data) >= 4:
                            sample["protocol_location"] = PROTOCOL_LOCATIONS.get(data[3], f"未知/驱动扩展位置码0x{data[3]:02X}")
                            sample["direction"] = "发送" if data[2] & 0x80 else "接收/未标明发送"
                    continue
                motor_id = can_id - 0x10
                if motor_id not in motors:
                    standard_id = any(base < can_id <= base + 8 for base in (0, 0x10, 0x100, 0x200, 0x300))
                    if can_id != 0x7FF and not standard_id:
                        unmatched[f"0x{can_id:X}"] += 1
                    continue
                if size != 8 or data[0] & 0xF != motor_id:
                    events[f"J{motor_id}反馈格式或ID异常"] += 1
                    continue
                motor = motors[motor_id]
                previous = motor["last"] if motor["last"] is not None else started
                motor["max_gap"] = max(motor["max_gap"], now - previous)
                motor["first"] = now if motor["first"] is None else motor["first"]
                motor["last"] = now
                motor["frames"] += 1
                motor["last_status"] = data[0] >> 4
                motor["status_codes"].add(data[0] >> 4)
                history = motor["status_history"].setdefault(data[0] >> 4, {
                    "count": 0, "first_s": round(now - started, 6), "first_raw": data.hex(),
                })
                history["count"] += 1
                history["last_s"] = round(now - started, 6)
                history["last_raw"] = data.hex()
                motor["max_mos_c"] = max(motor["max_mos_c"], data[6])
                motor["max_rotor_c"] = max(motor["max_rotor_c"], data[7])
                motor["last_raw"] = data.hex()
                seen.add(motor_id)
            for motor_id in seen:
                motors[motor_id]["covered_rounds"] += 1
            if time.monotonic() >= next_snapshot:
                state = interface_info(name)["linkinfo"]["info_data"].get("state", "UNKNOWN")
                if state != bus_states[-1]:
                    bus_states.append(state)
                next_snapshot = time.monotonic() + 0.25
    ended = time.monotonic()
    after = interface_info(name)
    can = after["linkinfo"]["info_data"]
    if can.get("state", "UNKNOWN") != bus_states[-1]:
        bus_states.append(can.get("state", "UNKNOWN"))
    for motor in motors.values():
        last = motor.pop("last")
        motor.pop("first")
        motor["max_gap_ms"] = round(max(motor.pop("max_gap"), ended - (last or started)) * 1000, 3)
        motor["coverage"] = motor["covered_rounds"] / rounds
        motor["observed_hz"] = round(motor["frames"] / (ended - started), 2)
        motor["status_codes"] = sorted(motor["status_codes"])
    delta = {f"{direction}_{key}": counter_value(after, direction, key) - counter_value(before, direction, key)
             for direction in ("rx", "tx") for key in ("errors", "dropped")}
    return assess({
        "schema_version": 2, "checked_at": datetime.now(ZoneInfo("Asia/Shanghai")).isoformat(),
        "interface": name, "arm": arm_label(name), "mode": "被动监听" if passive else "只读查询",
        "rounds": rounds, "target_hz": hz, "duration_s": round(ended - started, 3),
        "late_rounds": late_rounds, "bus_states": bus_states, "counter_delta": delta,
        "error_events": dict(events), "socket_drops": socket_drops,
        "error_frame_count": error_frame_count, "error_samples": list(error_samples.values()),
        "unmatched_ids": dict(unmatched), "motors": motors,
        "interface_before": before, "interface_after": after,
        "criteria": {"min_round_coverage": 0.95, "max_feedback_gap_ms": 100,
                     "new_bus_errors_allowed": 0, "temperature_warning_c": 75},
    })


def format_report(report):
    label = report.get("arm", arm_label(report["interface"]))
    before = report.get("interface_before", {}).get("linkinfo", {}).get("info_data", {})
    after = report.get("interface_after", {}).get("linkinfo", {}).get("info_data", {})
    lines = [f"[{report['result']}] {label} {report['interface']} 通信与电机状态检查",
             f"时间：{report['checked_at']}  模式：{report['mode']}",
             f"测试：{report['duration_s']}秒 / {report['rounds']}轮 / 目标{report['target_hz']}Hz",
             f"通信检查：{report['communication_result']}；电机上报状态检查：{report['motor_status_result']}",
             "总线状态：" + " → ".join(report["bus_states"]),
             f"控制器TX/RX错误计数：检查前{before.get('berr_counter', '驱动未提供')} → "
             f"检查后{after.get('berr_counter', '驱动未提供')}",
             f"本次新增错误/丢帧：{report['counter_delta']}，检查socket丢帧：{report['socket_drops']}",
             "电机       有反馈轮数       覆盖率    接收Hz   最大间隔ms  最后状态  最高MOS/转子°C"]
    for motor_id, motor in report["motors"].items():
        code = motor["last_status"]
        state = "无反馈" if code is None else f"{STATUS_NAMES.get(code, '未知')}(0x{code:X})"
        temperature = f"{motor['max_mos_c']}/{motor['max_rotor_c']}" if motor["frames"] else "--/--"
        lines.append(f"J{motor_id}{'(夹爪)' if str(motor_id) == '8' else '      '}  "
                     f"{motor['covered_rounds']:>4}/{report['rounds']:<4}  {motor['coverage']:>7.1%}  "
                     f"{motor['observed_hz']:>7.1f}  {motor['max_gap_ms']:>10.1f}  "
                     f"{state:<6}  {temperature}")
    if report["error_events"]:
        lines.append(f"内核错误/状态帧数：{report.get('error_frame_count', '旧报告未记录')}；分类可重叠，不能直接相加。")
        lines.append("错误帧分类：" + str(report["error_events"]))
    for problem in report["problems"]:
        lines.append("[FAIL] " + problem)
    for warning in report["warnings"]:
        lines.append("[WARN] " + warning)
    for finding in report.get("findings", []):
        lines.append(f"\n[{finding['code']}] {finding['scope']}：{finding['observation']}")
        lines.append("  含义：" + finding["meaning"])
        if finding.get("status_hex"):
            lines.append("  电机状态码：" + finding["status_hex"])
        evidence = finding.get("evidence", {})
        if evidence:
            lines.append(f"  出现{evidence['count']}次，首次{evidence['first_s']}s，最后{evidence['last_s']}s；"
                         f"首次原始帧={evidence['first_raw']}，最后原始帧={evidence['last_raw']}")
        for suggestion in finding["suggestions"]:
            lines.append("  建议：" + suggestion)
    if report.get("error_samples"):
        lines.append("\nCAN错误帧样本（最多16种，便于核对驱动或固件）：")
        for sample in report["error_samples"]:
            lines.append(f"  {sample['can_id']}#{sample['data_hex']} 次数={sample['count']} "
                         f"时间={sample['first_s']}～{sample['last_s']}s "
                         f"{sample.get('direction', '')} {sample.get('protocol_location', '')}")
    if report["result"] == "PASS":
        lines.append("[PASS] 本次测试内通信达标，所有被检查电机均未报告故障。")
    lines.append("已失能是正常状态。覆盖率表示采样窗口内收到有效反馈，不是CAN协议逐包丢包率。")
    lines.append("左右臂标签按can0=右、can1=左约定；USB插拔后请核对实际接口。建议为可能原因，不是硬件损坏定论。")
    lines.append("本检查不使能、不运动、不清错；不能证明机械结构、零点或负载能力正常。")
    return "\n".join(lines)


def check(name, rounds=30):
    """Compatibility entry point for the existing sampling-point tuner."""
    report = diagnose(name, rounds, 25.0, list(range(1, 9)))
    print(f"[{report['result']}] {name}: {' → '.join(report['bus_states'])}，"
          f"新增错误 {report['counter_delta']}，"
          + " ".join(f"J{i}={m['covered_rounds']}/{rounds}" for i, m in report["motors"].items()), flush=True)
    return report["result"] == "PASS"


def configure(name, original, data_sample_point, data_sjw):
    bit = original["bittiming"]
    data = original["data_bittiming"]
    subprocess.run(["sudo", "-n", "ip", "link", "set", name, "down"], check=True)
    try:
        subprocess.run([
            "sudo", "-n", "ip", "link", "set", name, "type", "can",
            "bitrate", str(bit["bitrate"]), "sample-point", str(bit["sample_point"]),
            "sjw", str(bit["sjw"]), "dbitrate", str(data["bitrate"]),
            "dsample-point", str(data_sample_point), "dsjw", str(data_sjw), "fd", "on",
        ], check=True)
    finally:
        subprocess.run(["sudo", "-n", "ip", "link", "set", name, "up"], check=True)


def tune(name):
    # A controller must not be commanding the interface while it is reset.
    if controller_running():
        raise RuntimeError("请先退出 ros2_control_node，再测试采样点")
    original = interface_info(name)["linkinfo"]["info_data"]
    if "FD" not in original.get("ctrlmode", []):
        raise RuntimeError("请先配置 CAN FD 接口")
    subprocess.run(["sudo", "-v"], check=True)
    selected = False
    try:
        data = original["data_bittiming"]
        profiles = [(data["sample_point"], data["sjw"]), (0.6, 1), (0.7, 1), (0.8, 1), (0.875, 1)]
        for sample_point, sjw in dict.fromkeys(profiles):
            print(f"\n测试数据段采样点={sample_point}，DSJW={sjw}（保持原波特率，仅查询）", flush=True)
            configure(name, original, sample_point, sjw)
            time.sleep(0.1)
            if check(name):
                print("首次检查通过，继续复查。", flush=True)
                if check(name, rounds=60):
                    selected = True
                    print("已保留通过复查的电脑端配置。未使能电机；可以重新运行启动脚本。")
                    return True
    finally:
        if not selected:
            data = original["data_bittiming"]
            configure(name, original, data["sample_point"], data["sjw"])
            print("未找到通过检查的配置，已恢复原采样点。请检查线束、终端电阻或电机端参数。")
    return False


def parse_motor_ids(value):
    try:
        result = set()
        for item in value.split(","):
            if "-" in item:
                first, last = map(int, item.split("-"))
                if first > last:
                    raise ValueError()
                result.update(range(first, last + 1))
            else:
                result.add(int(item))
        if not result or not result.issubset(range(1, 9)):
            raise ValueError()
        return sorted(result)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("电机ID应为1～8，例如 1-8、1-7 或 1,2,3") from exc


def save_report(report, text, destination=None):
    if destination:
        path = Path(destination).expanduser().resolve()
        if path.suffix.lower() != ".json":
            path = path.with_suffix(".json")
    else:
        stamp = datetime.now(ZoneInfo("Asia/Shanghai")).strftime("%Y%m%d_%H%M%S_%f")
        path = Path(__file__).resolve().parents[1] / "logs" / "can_diagnostics" / f"{report['interface']}_{stamp}.json"
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(json.dumps(report, ensure_ascii=False, indent=2) + "\n", encoding="utf-8")
    path.with_suffix(".txt").write_text(text + "\n", encoding="utf-8")
    print(f"报告：{path.with_suffix('.txt')}\n数据：{path}", flush=True)


def main():
    parser = argparse.ArgumentParser(
        description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter,
        epilog="例子：\n  python3 tools/check_can.py\n  python3 tools/check_can.py --duration 30\n"
               "  python3 tools/check_can.py --can can1 --duration 30\n"
               "  python3 tools/check_can.py --can can1 --ids 1-7\n"
               "退出码：0=PASS，1=FAIL，2=检查未完成，3=WARN。只评估测试期间，历史错误不直接判失败。",
    )
    parser.add_argument("--can", default="can0", help="CAN接口：右臂can0，左臂can1（按本机约定）")
    parser.add_argument("--duration", type=float, default=5.0, help="测试秒数，默认5秒")
    parser.add_argument("--hz", type=float, default=100.0, help="采样/查询频率，默认100Hz")
    parser.add_argument("--ids", type=parse_motor_ids, default=parse_motor_ids("1-8"), help="默认1-8含夹爪；仅手臂可用1-7")
    parser.add_argument("--passive", action="store_true", help="只监听已有反馈，不发送查询")
    parser.add_argument("--report", help="JSON报告路径，同时保存同名txt；默认保存到logs/can_diagnostics")
    parser.add_argument("--no-report", action="store_true", help="仅输出到终端")
    parser.add_argument("--tune", action="store_true", help="单独测试电脑端采样点，需要sudo，不启动真机")
    args = parser.parse_args()
    if not 0.1 <= args.duration <= 600 or not 1 <= args.hz <= 200:
        parser.error("--duration 应为0.1～600秒，--hz 应为1～200Hz")
    if args.no_report and args.report:
        parser.error("--no-report 与 --report 不能同时使用")
    try:
        if args.tune:
            return 0 if tune(args.can) else 1
        passive = args.passive or controller_running()
        if passive:
            print("使用被动监听：不发送查询，按现有控制流检查每个采样窗口的反馈。", flush=True)
        print(f"正在检查 {args.can}，{args.duration:g}秒、{args.hz:g}Hz，仅读取……", flush=True)
        report = diagnose(args.can, math.ceil(args.duration * args.hz), args.hz, args.ids, passive)
        text = format_report(report)
    except (OSError, RuntimeError, subprocess.CalledProcessError) as exc:
        detail = exc.stderr.strip() if isinstance(exc, subprocess.CalledProcessError) and exc.stderr else str(exc)
        code, meaning, suggestions = "CHECK_INCOMPLETE", "检查未完成，不能判断电机是否正常", ["核对接口是否存在、已UP且启用CAN FD"]
        if isinstance(exc, OSError) and exc.errno in ERRNO_HELP:
            code = errno.errorcode.get(exc.errno, "SOCKET_ERROR")
            meaning, suggestions = ERRNO_HELP[exc.errno]
        elif isinstance(exc, FileNotFoundError):
            code, meaning, suggestions = "MISSING_IP_COMMAND", "缺少ip命令或运行环境不完整", ["确认系统已安装iproute2，并检查PATH"]
        elif isinstance(exc, subprocess.CalledProcessError) and not Path("/sys/class/net", args.can).exists():
            code, meaning, suggestions = "INTERFACE_NOT_FOUND", "指定CAN接口不存在", ["检查USB适配器连接", "USB插拔后接口可能重新编号，请核对接口名称"]
        elif "DOWN" in detail:
            code, meaning, suggestions = "INTERFACE_DOWN", "接口存在但未启用", ["按电机的实际波特率配置并启用该CAN接口"]
        elif "CANFD" in detail.replace(" ", ""):
            code, meaning, suggestions = "FD_NOT_ENABLED", "接口没有启用CAN FD", ["核对电机模式及1Mbps/5Mbps设置后配置接口"]
        report = {"schema_version": 2, "result": "ERROR", "interface": args.can,
                  "arm": arm_label(args.can), "error": detail,
                  "findings": [{"code": code, "meaning": meaning, "suggestions": suggestions}],
                  "checked_at": datetime.now(ZoneInfo("Asia/Shanghai")).isoformat()}
        text = f"[ERROR] {arm_label(args.can)} {args.can} [{code}] {meaning}\n原始错误：{detail}\n"
        text += "\n".join("建议：" + item for item in suggestions)
        text += "\n不需要启动ROS；本次未形成完整诊断结论。"
    except KeyboardInterrupt:
        report = {"schema_version": 2, "result": "ERROR", "interface": args.can,
                  "arm": arm_label(args.can), "error": "检查被用户中断",
                  "checked_at": datetime.now(ZoneInfo("Asia/Shanghai")).isoformat(),
                  "findings": [{"code": "CHECK_INTERRUPTED", "meaning": "检查未完成",
                                "suggestions": ["保持连接稳定后重新运行，不能将中断结果视为通过"]}]}
        text = f"[ERROR] {arm_label(args.can)} {args.can} [CHECK_INTERRUPTED] 检查已中断，未形成完整结论。"
    print(text, flush=True)
    if not args.no_report:
        try:
            save_report(report, text, args.report)
        except OSError as exc:
            print(f"报告保存失败：{exc}", file=sys.stderr)
            return 2
    return {"PASS": 0, "FAIL": 1, "ERROR": 2, "WARN": 3}[report["result"]]


if __name__ == "__main__":
    sys.exit(main())
