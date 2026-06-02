#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
仿生灵巧手控制器
================
- 大拇指：4 个关节（HLS 舵机，ID 1~4）
- 食指/中指/无名指/小指：各 3 个关节（HLS 舵机，ID 5~16）
- 手腕：1 个关节（SMS/STS 舵机，ID 17）
- 共 17 个舵机

映射公式（线性插值）：
    servo_position = ratio × joint_angle_deg + offset
    joint_angle_deg = (servo_position - offset) / ratio

实测后修改 JOINT_CONFIG 中的 ratio 和 offset 即可校准。
"""

import sys
import os
import time
import math
import json

# 添加项目根目录到 sys.path
PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from scservo_sdk import *  # COMM_SUCCESS 等
from scservo_sdk.sms_sts import sms_sts
from scservo_sdk.hls import hls


# ============================================================
# 1. 关节配置（实测后修改 ratio / offset / angle_min / angle_max）
# ============================================================
# 每个关节:
#   servo_id   : 舵机 ID
#   type       : 'hls' 或 'sms_sts'
#   ratio      : 传动比（度→舵机位置）
#   offset     : 偏置（舵机位置）
#   angle_min  : 关节最小角度 (度)
#   angle_max  : 关节最大角度 (度)
#   name       : 关节名称（可选，方便调试）

JOINT_CONFIG = {
    # ---- 拇指 Thumb (4 个关节) ----
    "thumb": [
        {"servo_id": 12, "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "TCMC"},
        {"servo_id": 11, "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "TMCP"},
        {"servo_id": 9,  "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "TPIP"},
        {"servo_id": 10, "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "TDIP"},
    ],
    # ---- 食指 Index (3 个关节) ----
    "index": [
        {"servo_id": 7,  "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "IMCP"},
        {"servo_id": 6,  "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "IPIP"},
        {"servo_id": 5,  "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "IDIP"},
    ],
    # ---- 中指 Middle (3 个关节) ----
    "middle": [
        {"servo_id": 8,  "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "MMCP"},
        {"servo_id": 16, "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "MPIP"},
        {"servo_id": 1,  "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "MDIP"},
    ],
    # ---- 无名指 Ring (3 个关节) ----
    "ring": [
        {"servo_id": 13, "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "RMCP"},
        {"servo_id": 15, "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "RPIP"},
        {"servo_id": 14, "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "RDIP"},
    ],
    # ---- 小指 Pinky (3 个关节) ----
    "pinky": [
        {"servo_id": 4,  "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "PMCP"},
        {"servo_id": 2,  "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "PPIP"},
        {"servo_id": 3,  "type": "hls", "ratio": 11.38, "offset": 0,
         "angle_min": 0, "angle_max": 90, "name": "PDIP"},
    ],
    # ---- 手腕 Wrist (1 个关节) ----
    "wrist": [
        {"servo_id": 17, "type": "sms_sts", "ratio": 11.38, "offset": 0,
         "angle_min": -90, "angle_max": 90, "name": "Wrist"},
    ],
}

# 手指顺序（方便批量操作）
FINGER_NAMES = ["thumb", "index", "middle", "ring", "pinky", "wrist"]


# ============================================================
# 2. HandController 类
# ============================================================
class HandController:
    """仿生灵巧手控制器"""

    def __init__(self, port="COM8", baudrate=1000000, config=None):
        """
        初始化控制器
        :param port: 串口号
        :param baudrate: 波特率
        :param config: 关节配置字典，默认使用 JOINT_CONFIG
        """
        self.port = port
        self.baudrate = baudrate
        self.config = config or JOINT_CONFIG

        self.port_handler = None
        self.hls_handler = None        # HLS 协议处理器
        self.sms_sts_handler = None    # SMS/STS 协议处理器
        self._is_open = False

        # 默认运动参数
        self.default_speed = 100
        self.default_acceleration = 50
        self.default_torque = 500      # HLS 专用

    # ---------- 端口管理 ----------

    def open(self):
        """打开串口，初始化协议处理器"""
        self.port_handler = PortHandler(self.port)

        if not self.port_handler.openPort():
            raise IOError(f"无法打开端口: {self.port}")
        if not self.port_handler.setBaudRate(self.baudrate):
            self.port_handler.closePort()
            raise IOError(f"波特率设置失败: {self.baudrate}")

        self.hls_handler = hls(self.port_handler)
        self.sms_sts_handler = sms_sts(self.port_handler)
        self._is_open = True
        print(f"[HandController] 端口 {self.port} 已打开，波特率 {self.baudrate}")

    def close(self):
        """关闭串口"""
        if self.port_handler and self._is_open:
            self.port_handler.closePort()
            self._is_open = False
            print("[HandController] 端口已关闭")

    def __enter__(self):
        self.open()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        self.close()

    # ---------- 映射工具 ----------

    @staticmethod
    def angle_to_servo(angle_deg, joint_cfg):
        """关节角度 → 舵机位置"""
        ratio = joint_cfg["ratio"]
        offset = joint_cfg["offset"]
        return ratio * angle_deg + offset

    @staticmethod
    def servo_to_angle(servo_pos, joint_cfg):
        """舵机位置 → 关节角度"""
        ratio = joint_cfg["ratio"]
        offset = joint_cfg["offset"]
        if ratio == 0:
            return 0.0
        return (servo_pos - offset) / ratio

    def _clamp_angle(self, angle_deg, joint_cfg):
        """将角度限制在允许范围内"""
        return max(joint_cfg["angle_min"], min(joint_cfg["angle_max"], angle_deg))

    def _clamp_servo(self, servo_pos, joint_cfg):
        """将舵机位置限制在安全范围内"""
        servo_min = joint_cfg.get("servo_min", 0)
        servo_max = joint_cfg.get("servo_max", 4095)
        return max(servo_min, min(servo_max, servo_pos))

    def _get_handler(self, joint_cfg):
        """根据关节类型返回对应的协议处理器"""
        if joint_cfg["type"] == "hls":
            return self.hls_handler
        else:
            return self.sms_sts_handler

    # ---------- 单关节控制 ----------

    def set_joint_angle(self, finger, joint_idx, angle_deg,
                        speed=None, acceleration=None, wait=False):
        """
        控制单个关节到指定角度
        :param finger: 手指名称，如 "thumb", "index", "wrist"
        :param joint_idx: 关节索引（从 0 开始）
        :param angle_deg: 目标角度（度）
        :param speed: 速度，None 使用默认值
        :param acceleration: 加速度，None 使用默认值
        :param wait: 是否等待运动完成
        """
        if not self._is_open:
            raise RuntimeError("端口未打开，请先调用 open()")

        if finger not in self.config:
            raise ValueError(f"未知手指: {finger}，可选: {list(self.config.keys())}")

        joints = self.config[finger]
        if joint_idx < 0 or joint_idx >= len(joints):
            raise ValueError(f"关节索引 {joint_idx} 超出范围 (0~{len(joints)-1})")

        jcfg = joints[joint_idx]
        angle_deg = self._clamp_angle(angle_deg, jcfg)
        servo_pos = self.angle_to_servo(angle_deg, jcfg)
        servo_pos = self._clamp_servo(servo_pos, jcfg)
        servo_pos = int(round(servo_pos))

        spd = speed if speed is not None else self.default_speed
        acc = acceleration if acceleration is not None else self.default_acceleration
        servo_id = jcfg["servo_id"]
        handler = self._get_handler(jcfg)

        if jcfg["type"] == "hls":
            comm_result, error = handler.WritePosEx(
                servo_id, servo_pos, spd, acc, self.default_torque
            )
        else:
            comm_result, error = handler.WritePosEx(
                servo_id, servo_pos, spd, acc
            )

        if comm_result != COMM_SUCCESS:
            raise IOError(
                f"发送失败 [{finger} J{joint_idx} ID:{servo_id}]: "
                f"{handler.getTxRxResult(comm_result)}"
            )
        if error != 0:
            raise IOError(
                f"舵机错误 [{finger} J{joint_idx} ID:{servo_id}]: "
                f"{handler.getRxPacketError(error)}"
            )

        joint_name = jcfg.get("name", f"J{joint_idx}")
        print(f"  [{finger} {joint_name}] {angle_deg:.1f}° → 舵机位置 {servo_pos}")

        if wait:
            self._wait_joint_stop(servo_id, handler)

    def _wait_joint_stop(self, servo_id, handler, interval=0.05):
        """等待单个舵机停止运动"""
        while True:
            moving, comm_result, error = handler.ReadMoving(servo_id)
            if comm_result == COMM_SUCCESS and moving == 0:
                break
            time.sleep(interval)

    # ---------- 手指控制 ----------

    def set_finger_angles(self, finger, angles,
                          speed=None, acceleration=None, wait=False):
        """
        控制一根手指的多个关节
        :param finger: 手指名称
        :param angles: 角度列表，如 [0, 45, 90]
        :param speed: 速度
        :param acceleration: 加速度
        :param wait: 是否等待全部关节完成
        """
        if finger not in self.config:
            raise ValueError(f"未知手指: {finger}")
        joints = self.config[finger]
        if len(angles) != len(joints):
            raise ValueError(
                f"{finger} 有 {len(joints)} 个关节，但提供了 {len(angles)} 个角度"
            )

        print(f"[{finger}] 设置角度: {[f'{a:.1f}°' for a in angles]}")
        for i, angle in enumerate(angles):
            self.set_joint_angle(finger, i, angle, speed, acceleration, wait=False)

        if wait:
            # 等待所有关节停止
            for jcfg in joints:
                handler = self._get_handler(jcfg)
                self._wait_joint_stop(jcfg["servo_id"], handler)
            print(f"[{finger}] 运动完成")

    # ---------- 整手控制 ----------

    def set_all_angles(self, angles_dict,
                       speed=None, acceleration=None, wait=False):
        """
        同时控制整只手
        :param angles_dict: 字典，如 {"thumb": [0,0,0,0], "index": [0,0,0], ...}
        :param speed: 速度
        :param acceleration: 加速度
        :param wait: 是否等待全部完成
        """
        print("=" * 50)
        print("整手控制")
        for finger, angles in angles_dict.items():
            self.set_finger_angles(finger, angles, speed, acceleration, wait=False)

        if wait:
            for finger, angles in angles_dict.items():
                for jcfg in self.config[finger]:
                    handler = self._get_handler(jcfg)
                    self._wait_joint_stop(jcfg["servo_id"], handler)
            print("整手运动完成")
        print("=" * 50)

    # ---------- 读取角度 ----------

    def read_joint_angle(self, finger, joint_idx):
        """读取单个关节的当前角度"""
        if not self._is_open:
            raise RuntimeError("端口未打开")

        jcfg = self.config[finger][joint_idx]
        handler = self._get_handler(jcfg)
        pos, comm_result, error = handler.ReadPos(jcfg["servo_id"])

        if comm_result != COMM_SUCCESS:
            print(f"  读取失败 [{finger} J{joint_idx} ID:{jcfg['servo_id']}]")
            return None

        angle = self.servo_to_angle(pos, jcfg)
        joint_name = jcfg.get("name", f"J{joint_idx}")
        print(f"  [{finger} {joint_name}] 舵机位置 {pos} → {angle:.1f}°")
        return angle

    def read_finger_angles(self, finger):
        """读取一根手指所有关节的角度"""
        angles = []
        for i in range(len(self.config[finger])):
            a = self.read_joint_angle(finger, i)
            angles.append(a)
        return angles

    def read_all_angles(self):
        """读取所有关节角度"""
        result = {}
        for finger in self.config:
            print(f"[{finger}]")
            result[finger] = self.read_finger_angles(finger)
        return result

    # ---------- Ping ----------

    def ping_joint(self, finger, joint_idx):
        """Ping 单个关节"""
        if not self._is_open:
            raise RuntimeError("端口未打开")

        jcfg = self.config[finger][joint_idx]
        handler = self._get_handler(jcfg)
        model, comm_result, error = handler.ping(jcfg["servo_id"])

        if comm_result != COMM_SUCCESS:
            print(f"  [ID:{jcfg['servo_id']:03d}] Ping 失败")
            return False
        if error != 0:
            print(f"  [ID:{jcfg['servo_id']:03d}] 错误: {handler.getRxPacketError(error)}")
            return False

        joint_name = jcfg.get("name", f"J{joint_idx}")
        print(f"  [{finger} {joint_name}] ID:{jcfg['servo_id']:03d} 在线，型号: {model}")
        return True

    def ping_all(self):
        """Ping 所有舵机"""
        print("=" * 50)
        print("Ping 所有舵机")
        all_ok = True
        for finger in self.config:
            print(f"[{finger}]")
            for i in range(len(self.config[finger])):
                if not self.ping_joint(finger, i):
                    all_ok = False
        if all_ok:
            print("✓ 所有舵机在线")
        else:
            print("✗ 部分舵机无响应")
        print("=" * 50)
        return all_ok

    # ---------- 校准数据加载/保存 ----------

    def load_calibration(self, json_path):
        """
        从 JSON 文件加载校准数据，更新 config 中的 ratio 和 offset
        :param json_path: calibration.json 文件路径
        """
        with open(json_path, "r", encoding="utf-8") as f:
            cal_data = json.load(f)

        updated = 0
        for finger, joints_cal in cal_data.items():
            if finger not in self.config:
                print(f"  [警告] 未知手指 '{finger}'，跳过")
                continue
            for i, jcal in enumerate(joints_cal):
                if i >= len(self.config[finger]):
                    break
                cfg = self.config[finger][i]
                if "ratio" in jcal:
                    cfg["ratio"] = jcal["ratio"]
                if "offset" in jcal:
                    cfg["offset"] = jcal["offset"]
                if "angle_min" in jcal:
                    cfg["angle_min"] = jcal["angle_min"]
                if "angle_max" in jcal:
                    cfg["angle_max"] = jcal["angle_max"]
                if "servo_min" in jcal:
                    cfg["servo_min"] = jcal["servo_min"]
                if "servo_max" in jcal:
                    cfg["servo_max"] = jcal["servo_max"]
                updated += 1

        print(f"[HandController] 已从 {json_path} 加载校准数据，更新 {updated} 个关节")

    def save_calibration(self, json_path):
        """
        将当前 config 中的 ratio/offset 保存到 JSON 文件
        :param json_path: 保存路径
        """
        cal_data = {}
        for finger, joints in self.config.items():
            cal_data[finger] = []
            for jcfg in joints:
                entry = {
                    "servo_id": jcfg["servo_id"],
                    "name": jcfg.get("name", ""),
                    "ratio": jcfg["ratio"],
                    "offset": jcfg["offset"],
                    "angle_min": jcfg["angle_min"],
                    "angle_max": jcfg["angle_max"],
                }
                if "servo_min" in jcfg:
                    entry["servo_min"] = jcfg["servo_min"]
                if "servo_max" in jcfg:
                    entry["servo_max"] = jcfg["servo_max"]
                cal_data[finger].append(entry)

        with open(json_path, "w", encoding="utf-8") as f:
            json.dump(cal_data, f, indent=2, ensure_ascii=False)

        print(f"[HandController] 校准数据已保存到 {json_path}")

    # ---------- 预设手势 ----------

    def open_hand(self, speed=None, acceleration=None, wait=True):
        """张开手掌（所有关节 0°）"""
        angles_dict = {}
        for finger in self.config:
            angles_dict[finger] = [0.0] * len(self.config[finger])
        print(">>> 张开手掌")
        self.set_all_angles(angles_dict, speed, acceleration, wait)

    def close_hand(self, speed=None, acceleration=None, wait=True,
                   finger_angles=None):
        """
        握拳
        :param finger_angles: 可选，自定义每个手指的弯曲角度。
                              默认所有关节弯曲 90°（大拇指 45°）。
        """
        if finger_angles is None:
            finger_angles = {
                "thumb":  [45, 45, 45, 45],
                "index":  [90, 90, 90],
                "middle": [90, 90, 90],
                "ring":   [90, 90, 90],
                "pinky":  [90, 90, 90],
                "wrist":  [0],
            }
        print(">>> 握拳")
        self.set_all_angles(finger_angles, speed, acceleration, wait)

    def pinch(self, speed=None, acceleration=None, wait=True):
        """捏合手势（大拇指 + 食指）"""
        angles_dict = {
            "thumb":  [0, 0, 60, 60],
            "index":  [60, 60, 0],
            "middle": [0, 0, 0],
            "ring":   [0, 0, 0],
            "pinky":  [0, 0, 0],
            "wrist":  [0],
        }
        print(">>> 捏合")
        self.set_all_angles(angles_dict, speed, acceleration, wait)

    def peace_sign(self, speed=None, acceleration=None, wait=True):
        """比 V 手势（食指 + 中指伸直，其余弯曲）"""
        angles_dict = {
            "thumb":  [45, 45, 45, 45],
            "index":  [0, 0, 0],
            "middle": [0, 0, 0],
            "ring":   [90, 90, 90],
            "pinky":  [90, 90, 90],
            "wrist":  [0],
        }
        print(">>> V 手势")
        self.set_all_angles(angles_dict, speed, acceleration, wait)

    def point(self, speed=None, acceleration=None, wait=True):
        """指向前方（食指伸直，其余弯曲）"""
        angles_dict = {
            "thumb":  [45, 45, 45, 45],
            "index":  [0, 0, 0],
            "middle": [90, 90, 90],
            "ring":   [90, 90, 90],
            "pinky":  [90, 90, 90],
            "wrist":  [0],
        }
        print(">>> 指向")
        self.set_all_angles(angles_dict, speed, acceleration, wait)

    def ok_sign(self, speed=None, acceleration=None, wait=True):
        """OK 手势（大拇指 + 食指圈，其余伸直）"""
        angles_dict = {
            "thumb":  [0, 0, 60, 60],
            "index":  [60, 60, 0],
            "middle": [0, 0, 0],
            "ring":   [0, 0, 0],
            "pinky":  [0, 0, 0],
            "wrist":  [0],
        }
        print(">>> OK 手势")
        self.set_all_angles(angles_dict, speed, acceleration, wait)


# ============================================================
# 3. 辅助函数：快速生成整手角度字典
# ============================================================
def make_hand_angles(
    thumb=None, index=None, middle=None,
    ring=None, pinky=None, wrist=None
):
    """
    快速构建角度字典
    用法: make_hand_angles(thumb=[0,0,0,0], index=[0,0,0], ...)
    """
    d = {}
    if thumb is not None:
        d["thumb"] = thumb
    if index is not None:
        d["index"] = index
    if middle is not None:
        d["middle"] = middle
    if ring is not None:
        d["ring"] = ring
    if pinky is not None:
        d["pinky"] = pinky
    if wrist is not None:
        d["wrist"] = wrist
    return d


# ============================================================
# 4. 舵机滑块控制演示
# ============================================================

# 各舵机可调范围（未列出的 ID 滑块禁用，只读显示）
SERVO_RANGES = {
    1:  (700,  1700),    # MDIP
    2:  (300,  1300),    # PPIP
    3:  (300,  1300),    # PDIP
    4:  (700,  1100),    # PMCP
    5:  (1300, 2100),    # IDIP
    6:  (300,  1300),    # IPIP
    7:  (1700, 1100),    # IMCP（反向）
    9:  (0,    1100),    # TPIP
    10: (1800, 900),     # TDIP（反向）
    11: (1000, 1300),    # TMCP
    12: (1200, 2100),    # TCMC
    13: (750,  1250),    # RMCP
    14: (1300, 2000),    # RDIP
    15: (2000, 2700),    # RPIP
    16: (1600, 2400),    # MPIP
    17: (0,    4095),     # Wrist
}


def demo():
    """舵机滑块控制界面 —— 读取 + 滑块调节"""
    import tkinter as tk

    # ---- 打开控制器 ----
    hand = HandController(port="COM8", baudrate=1000000)
    hand.open()

    # 收集所有关节的平铺列表
    all_joints = []
    for finger in FINGER_NAMES:
        for i, jcfg in enumerate(hand.config[finger]):
            all_joints.append((finger, i, jcfg))

    # ---- 防止读位置时触发写入 ----
    _suppress = {"on": False}

    # ---- GUI ----
    root = tk.Tk()
    root.title("仿生灵巧手 — 舵机控制面板")
    root.configure(bg="#2b2b2b")
    root.resizable(True, True)

    sliders = {}  # servo_id -> IntVar

    # ── 回调：滑块拖动 → 发送舵机命令 ──
    def on_slider(servo_id, jcfg, var):
        if _suppress["on"]:
            return
        value = int(var.get())
        handler = hand._get_handler(jcfg)
        if jcfg["type"] == "hls":
            comm_result, error = handler.WritePosEx(
                servo_id, value, 100, 50, 500
            )
        else:
            comm_result, error = handler.WritePosEx(
                servo_id, value, 100, 50
            )
        if comm_result != 0:
            print(f"  ⚠ ID:{servo_id} 通信失败")
        if error != 0:
            print(f"  ⚠ ID:{servo_id} 舵机错误")

    # ── 刷新：读取所有舵机位置 ──
    def refresh_all():
        _suppress["on"] = True
        for finger, i, jcfg in all_joints:
            servo_id = jcfg["servo_id"]
            handler = hand._get_handler(jcfg)
            pos, comm_result, error = handler.ReadPos(servo_id)
            if comm_result == 0 and servo_id in sliders:
                sliders[servo_id].set(pos)
        _suppress["on"] = False
        print("✓ 已刷新所有舵机位置")

    # ── 关闭窗口 ──
    def on_closing():
        hand.close()
        root.destroy()

    root.protocol("WM_DELETE_WINDOW", on_closing)

    # ── 标题 ──
    tk.Label(
        root, text="仿生灵巧手  舵机控制面板",
        font=("Microsoft YaHei", 16, "bold"),
        fg="white", bg="#2b2b2b"
    ).pack(pady=(10, 5))

    # ── 按钮栏 ──
    btn_frame = tk.Frame(root, bg="#2b2b2b")
    btn_frame.pack(fill=tk.X, padx=15, pady=(0, 8))

    tk.Button(
        btn_frame, text="🔄 刷新读取", font=("Microsoft YaHei", 11),
        command=refresh_all, bg="#4a9eff", fg="white",
        activebackground="#3a8eef", activeforeground="white",
        relief=tk.FLAT, padx=15, pady=5, cursor="hand2"
    ).pack(side=tk.LEFT, padx=5)

    # ── 手指分组区域（3列 × 2行）──
    grid = tk.Frame(root, bg="#2b2b2b")
    grid.pack(fill=tk.BOTH, expand=True, padx=10, pady=(0, 10))

    finger_positions = [
        ("thumb",  0, 0), ("index",  0, 1), ("middle", 0, 2),
        ("ring",   0, 3), ("pinky",  0, 4), ("wrist",  0, 5),
    ]

    for finger, row, col in finger_positions:
        joints = hand.config[finger]

        frame = tk.LabelFrame(
            grid, text=f"  {finger}  ",
            font=("Microsoft YaHei", 11, "bold"),
            fg="#4a9eff", bg="#2b2b2b", labelanchor="n",
            bd=1, relief=tk.GROOVE
        )
        frame.grid(row=row, column=col, padx=6, pady=6, sticky="nsew")
        grid.columnconfigure(col, weight=1)

        for i, jcfg in enumerate(joints):
            sid = jcfg["servo_id"]
            jname = jcfg.get("name", f"J{i}")
            adjustable = sid in SERVO_RANGES

            # ── 每个关节的小卡片 ──
            card = tk.Frame(frame, bg="#3c3c3c", bd=1, relief=tk.GROOVE)
            card.pack(fill=tk.X, padx=5, pady=3)

            # 标签
            if adjustable:
                lo, hi = SERVO_RANGES[sid]
                txt = f"ID:{sid}  {jname}  ({lo}~{hi})"
                fg_color = "#ffffff"
            else:
                txt = f"ID:{sid}  {jname}  [只读]"
                fg_color = "#888888"

            tk.Label(
                card, text=txt,
                font=("Microsoft YaHei", 9),
                fg=fg_color, bg="#3c3c3c", anchor="w"
            ).pack(fill=tk.X, padx=5, pady=(3, 0))

            # 滑块
            var = tk.IntVar(value=0)

            if adjustable:
                from_val, to_val = SERVO_RANGES[sid]
            else:
                from_val, to_val = 0, 4095

            scale = tk.Scale(
                card, variable=var,
                from_=from_val, to=to_val,
                orient=tk.HORIZONTAL, length=220,
                bg="#3c3c3c", fg="white",
                troughcolor="#555555" if adjustable else "#3a3a3a",
                highlightthickness=0, sliderrelief=tk.FLAT,
                font=("Consolas", 9),
                command=lambda val, s=sid, jc=jcfg, v=var:
                    on_slider(s, jc, v)
            )

            if not adjustable:
                scale.configure(state=tk.DISABLED)

            scale.pack(fill=tk.X, padx=5, pady=(0, 3))

            sliders[sid] = var

    # ── 启动时读取一次 ──
    print("正在读取所有舵机位置...")
    refresh_all()
    print("就绪！拖动滑块控制舵机，关闭窗口退出。")

    root.mainloop()


if __name__ == "__main__":
    demo()
