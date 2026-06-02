#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
仿生灵巧手校准程序 v2.0
========================
交互式校准：舵机范围检测 + 两点标定

流程（每个关节）：
  1. 舵机范围检测：逐步试探找到真实的 servo_min / servo_max
  2. 两点标定：在安全范围内驱动到两个位置，用户测量关节角
  3. 自动计算 ratio、offset，并从舵机范围推导 angle_min、angle_max

映射公式：
    servo_position = ratio × joint_angle_deg + offset

校准数据保存到 calibration.json

使用方法：
    python calibrate.py
"""

import sys
import os
import time
import json

# 添加项目根目录到 sys.path
PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from hand_controller import HandController, JOINT_CONFIG, FINGER_NAMES

# 校准数据文件路径
CALIBRATION_FILE = os.path.join(PROJECT_ROOT, "calibration.json")


# ============================================================
# 辅助函数
# ============================================================
def input_float(prompt, default=None):
    """输入浮点数，支持默认值"""
    if default is not None:
        prompt = f"{prompt} (默认 {default}): "
    else:
        prompt = f"{prompt}: "
    while True:
        raw = input(prompt).strip()
        if raw == "" and default is not None:
            return default
        try:
            return float(raw)
        except ValueError:
            print("  ⚠ 请输入数字")


def input_int(prompt, default=None):
    """输入整数，支持默认值"""
    if default is not None:
        prompt = f"{prompt} (默认 {default}): "
    else:
        prompt = f"{prompt}: "
    while True:
        raw = input(prompt).strip()
        if raw == "" and default is not None:
            return default
        try:
            return int(raw)
        except ValueError:
            print("  ⚠ 请输入整数")


def input_yes_no(prompt, default=True):
    """输入 y/n"""
    suffix = "(Y/n)" if default else "(y/N)"
    raw = input(f"{prompt} {suffix}: ").strip().lower()
    if raw == "":
        return default
    return raw in ("y", "yes", "是")


# ============================================================
# 舵机底层操作
# ============================================================
def move_servo_raw(hand, jcfg, position, speed=20):
    """直接发送舵机位置（不经过角度映射）"""
    servo_id = jcfg["servo_id"]
    handler = hand._get_handler(jcfg)
    position = int(round(position))

    if jcfg["type"] == "hls":
        comm_result, error = handler.WritePosEx(
            servo_id, position, speed, 50, 500
        )
    else:
        comm_result, error = handler.WritePosEx(
            servo_id, position, speed, 50
        )

    if comm_result != 0:
        print(f"  ⚠ 通信失败: {handler.getTxRxResult(comm_result)}")
    if error != 0:
        print(f"  ⚠ 舵机错误: {handler.getRxPacketError(error)}")


def read_servo_raw(hand, jcfg):
    """直接读取舵机位置"""
    servo_id = jcfg["servo_id"]
    handler = hand._get_handler(jcfg)
    pos, comm_result, error = handler.ReadPos(servo_id)
    if comm_result != 0:
        print(f"  ⚠ 读取失败: {handler.getTxRxResult(comm_result)}")
        return None
    return pos


# ============================================================
# 舵机范围检测
# ============================================================
def detect_servo_range(hand, jcfg):
    """
    交互式检测舵机的真实转动范围

    流程：
    1. 读取当前位置
    2. 以当前位置为中心，逐步向两端试探
    3. 用户通过观察确认机械限位
    4. 返回 (servo_min, servo_max)
    """
    servo_id = jcfg["servo_id"]
    joint_name = jcfg.get("name", "unknown")

    print(f"\n  ┌──────────────────────────────────────────────────┐")
    print(f"  │  舵机范围检测  ID:{servo_id}  {joint_name}")
    print(f"  └──────────────────────────────────────────────────┘")

    # 读取当前位置
    current_pos = read_servo_raw(hand, jcfg)
    if current_pos is None:
        print("  ✗ 无法读取舵机位置，跳过")
        return None, None

    print(f"  当前舵机位置: {current_pos}")
    print()
    print("  ┌──────────────────────────────────────────────────┐")
    print("  │  将逐步驱动舵机，请观察并确认机械限位             │")
    print("  │  命令:                                           │")
    print("  │    +N  / -N   向正/负方向移动 N (如 +50, -10)     │")
    print("  │    go N       直接跳转到位置 N                    │")
    print("  │    ok         确认当前位置为限位                   │")
    print("  │    read       重新读取当前位置                     │")
    print("  │    quit       放弃此次检测                         │")
    print("  └──────────────────────────────────────────────────┘")

    # ---- 检测最小值 ----
    print(f"\n  ▶ 开始检测【最小值】（向一个方向直到机械限位）")
    test_pos = current_pos
    servo_min = None

    while servo_min is None:
        cmd = input(f"  当前位置 {test_pos}，输入命令: ").strip()
        if cmd == "":
            continue

        if cmd.lower() in ("quit", "q", "exit"):
            print("  放弃检测")
            return None, None

        elif cmd.lower() == "ok":
            servo_min = test_pos
            print(f"  ✓ 确认最小值: {servo_min}")

        elif cmd.lower() == "read":
            pos = read_servo_raw(hand, jcfg)
            if pos is not None:
                test_pos = pos
                print(f"  当前实际位置: {test_pos}")

        elif cmd.lower().startswith("go "):
            try:
                target = int(cmd[3:].strip())
                move_servo_raw(hand, jcfg, target, speed=20)
                time.sleep(1.0)
                actual = read_servo_raw(hand, jcfg)
                if actual is not None:
                    test_pos = actual
                    print(f"  已移动到: {test_pos}")
            except ValueError:
                print("  ⚠ 无效位置")

        elif cmd.startswith("+") or cmd.startswith("-"):
            try:
                delta = int(cmd)
                new_pos = test_pos + delta
                move_servo_raw(hand, jcfg, new_pos, speed=20)
                time.sleep(0.8)
                actual = read_servo_raw(hand, jcfg)
                if actual is not None:
                    test_pos = actual
                    print(f"  当前位置: {test_pos}")
            except ValueError:
                print("  ⚠ 无效命令，例如 +50 或 -30")
        else:
            print("  ⚠ 未知命令")

    # ---- 检测最大值 ----
    print(f"\n  ▶ 开始检测【最大值】（向另一个方向直到机械限位）")
    # 先回到中间位置
    mid = (servo_min + current_pos) // 2
    move_servo_raw(hand, jcfg, mid, speed=30)
    time.sleep(1.0)
    test_pos = read_servo_raw(hand, jcfg)
    if test_pos is None:
        test_pos = mid
    print(f"  已回到中间位置: {test_pos}")

    servo_max = None
    while servo_max is None:
        cmd = input(f"  当前位置 {test_pos}，输入命令: ").strip()
        if cmd == "":
            continue

        if cmd.lower() in ("quit", "q", "exit"):
            print("  放弃检测")
            return None, None

        elif cmd.lower() == "ok":
            servo_max = test_pos
            print(f"  ✓ 确认最大值: {servo_max}")

        elif cmd.lower() == "read":
            pos = read_servo_raw(hand, jcfg)
            if pos is not None:
                test_pos = pos
                print(f"  当前实际位置: {test_pos}")

        elif cmd.lower().startswith("go "):
            try:
                target = int(cmd[3:].strip())
                move_servo_raw(hand, jcfg, target, speed=20)
                time.sleep(1.0)
                actual = read_servo_raw(hand, jcfg)
                if actual is not None:
                    test_pos = actual
                    print(f"  已移动到: {test_pos}")
            except ValueError:
                print("  ⚠ 无效位置")

        elif cmd.startswith("+") or cmd.startswith("-"):
            try:
                delta = int(cmd)
                new_pos = test_pos + delta
                move_servo_raw(hand, jcfg, new_pos, speed=20)
                time.sleep(0.8)
                actual = read_servo_raw(hand, jcfg)
                if actual is not None:
                    test_pos = actual
                    print(f"  当前位置: {test_pos}")
            except ValueError:
                print("  ⚠ 无效命令，例如 +50 或 -30")
        else:
            print("  ⚠ 未知命令")

    # 确保 min < max
    if servo_min > servo_max:
        servo_min, servo_max = servo_max, servo_min
        print(f"  (已自动交换，确保 min < max)")

    print(f"\n  ╔══════════════════════════════════════╗")
    print(f"  ║  检测结果:                            ║")
    print(f"  ║    servo_min = {servo_min}")
    print(f"  ║    servo_max = {servo_max}")
    print(f"  ║    范围 = {servo_max - servo_min}")
    print(f"  ╚══════════════════════════════════════╝")

    return servo_min, servo_max


# ============================================================
# 两点标定
# ============================================================
def calibrate_single_joint(hand, finger, joint_idx, cal_data):
    """
    交互式校准单个关节：范围检测 + 两点标定

    流程：
    1. 检测舵机范围 servo_min / servo_max
    2. 在范围内选两个标定点，驱动舵机
    3. 用户测量并输入关节角
    4. 计算 ratio、offset、angle_min、angle_max
    """
    jcfg = hand.config[finger][joint_idx]
    servo_id = jcfg["servo_id"]
    joint_name = jcfg.get("name", f"J{joint_idx}")

    print(f"\n{'═' * 55}")
    print(f"  校准关节: [{finger} {joint_name}] ID:{servo_id} ({jcfg['type']})")
    print(f"{'═' * 55}")

    # 检查是否已有校准数据
    existing = None
    if finger in cal_data and joint_idx < len(cal_data[finger]):
        existing = cal_data[finger][joint_idx]
        if existing:
            print(f"  已有校准: ratio={existing.get('ratio', 'N/A')}, "
                  f"offset={existing.get('offset', 'N/A')}")
            print(f"  范围: servo [{existing.get('servo_min', '?')}, "
                  f"{existing.get('servo_max', '?')}]")

    # ---- 第一步：舵机范围检测 ----
    print(f"\n  第一步：检测舵机范围")
    print(f"  {'─' * 45}")

    if existing and "servo_min" in existing and "servo_max" in existing:
        use_existing = input_yes_no(
            f"  已有范围 [{existing['servo_min']}, {existing['servo_max']}]，是否直接使用",
            default=True
        )
        if use_existing:
            servo_min = existing["servo_min"]
            servo_max = existing["servo_max"]
            print(f"  ✓ 使用已有范围: {servo_min} ~ {servo_max}")
        else:
            servo_min, servo_max = detect_servo_range(hand, jcfg)
    else:
        servo_min, servo_max = detect_servo_range(hand, jcfg)

    if servo_min is None or servo_max is None:
        print("  ✗ 范围检测失败，跳过此关节")
        return

    # 检查范围是否有效
    if servo_max - servo_min < 50:
        print(f"  ✗ 范围过小 ({servo_max - servo_min})，可能检测有误，跳过")
        return

    # ---- 第二步：两点标定 ----
    print(f"\n  第二步：两点标定")
    print(f"  {'─' * 45}")

    # 在范围的 20% 和 80% 处选点
    range_span = servo_max - servo_min
    cal_pos1 = int(round(servo_min + range_span * 0.2))
    cal_pos2 = int(round(servo_min + range_span * 0.8))

    print(f"  安全范围: {servo_min} ~ {servo_max}")
    print(f"  自动选择标定点: 点1={cal_pos1}, 点2={cal_pos2}")

    use_auto = input_yes_no("  是否使用自动选择的标定点", default=True)
    if not use_auto:
        cal_pos1 = input_int(f"  输入第一个标定点位置", cal_pos1)
        cal_pos2 = input_int(f"  输入第二个标定点位置", cal_pos2)
        # 约束到安全范围
        cal_pos1 = max(servo_min, min(servo_max, cal_pos1))
        cal_pos2 = max(servo_min, min(servo_max, cal_pos2))

    # 驱动到点1
    print(f"\n  ▶ 驱动到标定点1: {cal_pos1}")
    move_servo_raw(hand, jcfg, cal_pos1, speed=30)
    time.sleep(1.5)
    actual_pos1 = read_servo_raw(hand, jcfg)
    if actual_pos1 is not None:
        cal_pos1 = actual_pos1
        print(f"  实际位置: {cal_pos1}")
    print("  请测量此时关节的物理角度")
    angle1 = input_float("  输入测量的关节角(°)", 0.0)

    # 驱动到点2
    print(f"\n  ▶ 驱动到标定点2: {cal_pos2}")
    move_servo_raw(hand, jcfg, cal_pos2, speed=30)
    time.sleep(1.5)
    actual_pos2 = read_servo_raw(hand, jcfg)
    if actual_pos2 is not None:
        cal_pos2 = actual_pos2
        print(f"  实际位置: {cal_pos2}")
    print("  请测量此时关节的物理角度")
    angle2 = input_float("  输入测量的关节角(°)", 90.0)

    # ---- 第三步：计算 ----
    angle_diff = angle2 - angle1
    if abs(angle_diff) < 0.5:
        print("  ✗ 两个角度太接近，无法计算，跳过")
        return

    ratio = (cal_pos2 - cal_pos1) / angle_diff
    offset = cal_pos1 - ratio * angle1

    # 从舵机范围推导角度范围
    angle_at_min = (servo_min - offset) / ratio
    angle_at_max = (servo_max - offset) / ratio
    angle_min_cal = min(angle_at_min, angle_at_max)
    angle_max_cal = max(angle_at_min, angle_at_max)

    print(f"\n  ╔════════════════════════════════════════════╗")
    print(f"  ║  校准结果                                  ║")
    print(f"  ╠════════════════════════════════════════════╣")
    print(f"  ║  ratio  = {ratio:<12.4f}                       ║")
    print(f"  ║  offset = {offset:<12.2f}                       ║")
    print(f"  ║                                             ║")
    print(f"  ║  舵机范围: {servo_min} ~ {servo_max}")
    print(f"  ║  角度范围: {angle_min_cal:.1f}° ~ {angle_max_cal:.1f}°")
    print(f"  ║                                             ║")
    print(f"  ║  验证:                                      ║")
    print(f"  ║    {angle1:.1f}° → servo = {ratio * angle1 + offset:.1f}  (实际 {cal_pos1})")
    print(f"  ║    {angle2:.1f}° → servo = {ratio * angle2 + offset:.1f}  (实际 {cal_pos2})")
    print(f"  ╚════════════════════════════════════════════╝")

    # 用户确认角度范围
    print(f"\n  计算得到的角度范围: [{angle_min_cal:.1f}°, {angle_max_cal:.1f}°]")
    use_cal_range = input_yes_no("  是否使用此角度范围", default=True)
    if use_cal_range:
        final_angle_min = round(angle_min_cal, 1)
        final_angle_max = round(angle_max_cal, 1)
    else:
        final_angle_min = input_float("  输入角度最小值(°)", round(angle_min_cal, 1))
        final_angle_max = input_float("  输入角度最大值(°)", round(angle_max_cal, 1))

    save = input_yes_no("  是否保存此校准结果", True)
    if save:
        # 更新 config
        jcfg["ratio"] = round(ratio, 4)
        jcfg["offset"] = round(offset, 2)
        jcfg["angle_min"] = final_angle_min
        jcfg["angle_max"] = final_angle_max

        # 更新 cal_data
        if finger not in cal_data:
            cal_data[finger] = []
        while len(cal_data[finger]) <= joint_idx:
            cal_data[finger].append({})

        cal_data[finger][joint_idx] = {
            "servo_id": servo_id,
            "name": joint_name,
            "type": jcfg["type"],
            "ratio": round(ratio, 4),
            "offset": round(offset, 2),
            "servo_min": servo_min,
            "servo_max": servo_max,
            "angle_min": final_angle_min,
            "angle_max": final_angle_max,
        }
        print("  ✓ 已保存")
    else:
        print("  已跳过")


# ============================================================
# 批量校准 / 验证
# ============================================================
def calibrate_finger(hand, finger, cal_data):
    """校准一整根手指"""
    joints = hand.config[finger]
    print(f"\n{'═' * 55}")
    print(f"  校准手指: {finger} ({len(joints)} 个关节)")
    print(f"{'═' * 55}")

    for i in range(len(joints)):
        jcfg = joints[i]
        print(f"\n  >> 关节 {i}: {jcfg.get('name', f'J{i}')} (ID:{jcfg['servo_id']})")
        do = input_yes_no(f"  是否校准此关节", True)
        if do:
            calibrate_single_joint(hand, finger, i, cal_data)
            save_json(cal_data, CALIBRATION_FILE)
        else:
            print("  跳过")


def calibrate_all(hand, cal_data):
    """批量校准所有关节"""
    print("\n" + "═" * 55)
    print("  批量校准所有关节")
    print("═" * 55)

    for finger in hand.config:
        calibrate_finger(hand, finger, cal_data)
        save_json(cal_data, CALIBRATION_FILE)

    print("\n✓ 所有关节校准完毕")


def verify_calibration(hand, cal_data):
    """验证校准结果：驱动到几个角度看是否正确"""
    print("\n" + "═" * 55)
    print("  验证校准结果")
    print("═" * 55)

    # 加载校准数据到 config
    for finger, joints_cal in cal_data.items():
        if finger not in hand.config:
            continue
        for i, jcal in enumerate(joints_cal):
            if i >= len(hand.config[finger]):
                break
            cfg = hand.config[finger][i]
            if "ratio" in jcal:
                cfg["ratio"] = jcal["ratio"]
            if "offset" in jcal:
                cfg["offset"] = jcal["offset"]
            if "angle_min" in jcal:
                cfg["angle_min"] = jcal["angle_min"]
            if "angle_max" in jcal:
                cfg["angle_max"] = jcal["angle_max"]

    for finger, joints_cal in cal_data.items():
        if finger not in hand.config:
            continue
        for i, jcal in enumerate(joints_cal):
            if not jcal or "ratio" not in jcal:
                continue
            if i >= len(hand.config[finger]):
                break

            jcfg = hand.config[finger][i]
            servo_id = jcfg["servo_id"]
            joint_name = jcfg.get("name", f"J{i}")

            servo_min = jcal.get("servo_min", 0)
            servo_max = jcal.get("servo_max", 4095)
            angle_min = jcal.get("angle_min", 0)
            angle_max = jcal.get("angle_max", 90)

            print(f"\n  [{finger} {joint_name}] ID:{servo_id}")
            print(f"    ratio={jcfg['ratio']}, offset={jcfg['offset']}")
            print(f"    舵机范围: [{servo_min}, {servo_max}]")
            print(f"    角度范围: [{angle_min}°, {angle_max}°]")

            while True:
                test_a = input_float(f"    输入测试角度(°) (输入 -999 跳过)", -999)
                if test_a == -999:
                    break

                # 约束角度范围
                test_a = max(angle_min, min(angle_max, test_a))
                servo_pos = jcfg["ratio"] * test_a + jcfg["offset"]
                servo_pos = int(round(servo_pos))

                # 约束舵机范围
                servo_pos = max(servo_min, min(servo_max, servo_pos))

                print(f"    → 关节 {test_a:.1f}° → 舵机位置 {servo_pos}")
                do_test = input_yes_no("    是否驱动测试", True)
                if do_test:
                    move_servo_raw(hand, jcfg, servo_pos, speed=50)
                    time.sleep(1.5)
                    actual = read_servo_raw(hand, jcfg)
                    print(f"    实际位置: {actual}")

                    ok = input_yes_no("    角度看起来正确吗", True)
                    if not ok:
                        print("    建议重新校准此关节")

    print("\n验证完毕")


# ============================================================
# 读取 / 手动控制
# ============================================================
def read_all_raw(hand):
    """读取所有舵机原始位置"""
    print("\n" + "═" * 55)
    print("  读取所有舵机原始位置")
    print("═" * 55)
    for finger in hand.config:
        print(f"\n  [{finger}]")
        for i, jcfg in enumerate(hand.config[finger]):
            servo_id = jcfg["servo_id"]
            joint_name = jcfg.get("name", f"J{i}")
            pos = read_servo_raw(hand, jcfg)
            if pos is not None:
                print(f"    ID:{servo_id:03d} {joint_name:20s} → {pos}")
            else:
                print(f"    ID:{servo_id:03d} {joint_name:20s} → 读取失败")


def manual_move(hand):
    """手动驱动单个舵机到指定位置"""
    print("\n" + "═" * 55)
    print("  手动舵机控制")
    print("═" * 55)

    # 列出所有舵机
    print("\n  可用舵机:")
    for finger in hand.config:
        for i, jcfg in enumerate(hand.config[finger]):
            print(f"    ID:{jcfg['servo_id']:03d}  {finger}/{jcfg.get('name', f'J{i}')}")

    servo_id = input_int("  输入舵机 ID")
    # 查找对应关节
    target_jcfg = None
    for finger in hand.config:
        for jcfg in hand.config[finger]:
            if jcfg["servo_id"] == servo_id:
                target_jcfg = jcfg
                break
        if target_jcfg:
            break

    if target_jcfg is None:
        print(f"  ⚠ 未找到 ID:{servo_id} 的关节配置")
        return

    # 先读取当前位置
    current = read_servo_raw(hand, target_jcfg)
    print(f"  当前位置: {current}")

    while True:
        raw = input("  输入目标位置 (q 退出): ").strip().lower()
        if raw in ("q", "quit", "exit", ""):
            break
        try:
            pos = int(raw)
        except ValueError:
            print("  ⚠ 请输入整数")
            continue

        move_servo_raw(hand, target_jcfg, pos, speed=50)
        time.sleep(0.5)
        actual = read_servo_raw(hand, target_jcfg)
        print(f"  → 目标 {pos}, 实际 {actual}")


def detect_range_single(hand, cal_data):
    """单独检测一个关节的舵机范围（不标定）"""
    print("\n  可选关节:")
    for finger in hand.config:
        joints = hand.config[finger]
        for i, jcfg in enumerate(joints):
            print(f"    {finger} [{i}] {jcfg.get('name', f'J{i}')} (ID:{jcfg['servo_id']})")

    finger = input("  输入手指名称: ").strip()
    if finger not in hand.config:
        print(f"  ⚠ 未知手指: {finger}")
        return

    joints = hand.config[finger]
    for i, j in enumerate(joints):
        print(f"    {i}: {j.get('name', f'J{i}')} (ID:{j['servo_id']})")
    idx = input_int("  输入关节索引")
    if idx < 0 or idx >= len(joints):
        print("  ⚠ 索引超出范围")
        return

    jcfg = joints[idx]
    servo_min, servo_max = detect_servo_range(hand, jcfg)

    if servo_min is not None and servo_max is not None:
        save_range = input_yes_no("  是否保存范围到校准数据", True)
        if save_range:
            if finger not in cal_data:
                cal_data[finger] = []
            while len(cal_data[finger]) <= idx:
                cal_data[finger].append({})
            entry = cal_data[finger][idx]
            entry["servo_id"] = jcfg["servo_id"]
            entry["name"] = jcfg.get("name", f"J{idx}")
            entry["type"] = jcfg["type"]
            entry["servo_min"] = servo_min
            entry["servo_max"] = servo_max
            save_json(cal_data, CALIBRATION_FILE)
    else:
        print("  ✗ 范围检测未完成")


# ============================================================
# JSON 读写
# ============================================================
def save_json(cal_data, path):
    """保存校准数据到 JSON"""
    with open(path, "w", encoding="utf-8") as f:
        json.dump(cal_data, f, indent=2, ensure_ascii=False)
    print(f"  ✓ 校准数据已保存到 {path}")


def load_json(path):
    """从 JSON 加载校准数据"""
    if not os.path.exists(path):
        return {}
    with open(path, "r", encoding="utf-8") as f:
        return json.load(f)


# ============================================================
# 主菜单
# ============================================================
def main():
    print("╔══════════════════════════════════════════════════╗")
    print("║     仿生灵巧手校准程序 v2.0                      ║")
    print("║     舵机范围检测 + 两点标定                      ║")
    print("╚══════════════════════════════════════════════════╝")
    print()
    print(f"校准文件: {CALIBRATION_FILE}")
    print()

    # 加载已有校准数据
    cal_data = load_json(CALIBRATION_FILE)
    if cal_data:
        print("发现已有校准文件，已加载。")

    # 打开控制器
    hand = HandController(port="COM8", baudrate=1000000)

    # 如果有校准数据，先应用
    try:
        hand.open()
        if cal_data:
            hand.load_calibration(CALIBRATION_FILE)
    except Exception as e:
        print(f"打开端口失败: {e}")
        print("请检查端口连接和占用情况")
        return

    try:
        while True:
            print("\n" + "─" * 50)
            print("  主菜单")
            print("─" * 50)
            print("  1. Ping 所有舵机")
            print("  2. 读取所有舵机当前位置")
            print("  3. 手动驱动舵机")
            print("  4. 检测舵机范围（单个关节，仅测范围）")
            print("  5. 校准单个关节（范围检测 + 两点标定）")
            print("  6. 校准单根手指")
            print("  7. 批量校准所有关节")
            print("  8. 验证校准结果")
            print("  9. 查看当前校准数据")
            print("  10. 保存校准数据")
            print("  0. 退出")
            print("─" * 50)

            choice = input("  请选择 [0-10]: ").strip()

            if choice == "1":
                hand.ping_all()

            elif choice == "2":
                read_all_raw(hand)

            elif choice == "3":
                manual_move(hand)

            elif choice == "4":
                detect_range_single(hand, cal_data)

            elif choice == "5":
                print("\n  可选关节:")
                for finger in hand.config:
                    joints = hand.config[finger]
                    for i, jcfg in enumerate(joints):
                        print(f"    {finger} [{i}] {jcfg.get('name', f'J{i}')} "
                              f"(ID:{jcfg['servo_id']})")

                finger = input("  输入手指名称: ").strip()
                if finger not in hand.config:
                    print(f"  ⚠ 未知手指: {finger}")
                    continue
                joints = hand.config[finger]
                for i, j in enumerate(joints):
                    print(f"    {i}: {j.get('name', f'J{i}')} (ID:{j['servo_id']})")
                idx = input_int("  输入关节索引")
                if 0 <= idx < len(joints):
                    calibrate_single_joint(hand, finger, idx, cal_data)
                    save_json(cal_data, CALIBRATION_FILE)
                else:
                    print("  ⚠ 索引超出范围")

            elif choice == "6":
                print("\n  可选手指:", list(hand.config.keys()))
                finger = input("  输入手指名称: ").strip()
                if finger in hand.config:
                    calibrate_finger(hand, finger, cal_data)
                else:
                    print(f"  ⚠ 未知手指: {finger}")

            elif choice == "7":
                calibrate_all(hand, cal_data)

            elif choice == "8":
                if not cal_data:
                    print("  ⚠ 没有校准数据，请先校准")
                else:
                    verify_calibration(hand, cal_data)

            elif choice == "9":
                if not cal_data:
                    print("  暂无校准数据")
                else:
                    print("\n  当前校准数据:")
                    print(json.dumps(cal_data, indent=2, ensure_ascii=False))

            elif choice == "10":
                save_json(cal_data, CALIBRATION_FILE)

            elif choice == "0":
                print("\n  退出校准程序")
                break
            else:
                print("  ⚠ 无效选择")

    finally:
        hand.close()

    # 最终保存
    if cal_data:
        save_json(cal_data, CALIBRATION_FILE)
        print(f"\n提示: 使用 hand.load_calibration('{CALIBRATION_FILE}') 加载校准数据")


if __name__ == "__main__":
    main()