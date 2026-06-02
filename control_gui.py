#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
仿生灵巧手控制界面
==================
输入关节角度（度） → 通过校准数据映射 → 控制舵机

自动加载 calibration.json 校准数据

使用方法：
    python control_gui.py
"""

import sys
import os
import time
import json
import threading
import tkinter as tk
from tkinter import ttk, messagebox, scrolledtext

# 添加项目根目录到 sys.path
PROJECT_ROOT = os.path.dirname(os.path.abspath(__file__))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from hand_controller import HandController, JOINT_CONFIG, FINGER_NAMES

# 校准数据文件
CALIBRATION_FILE = os.path.join(PROJECT_ROOT, "calibration.json")


class HandControlApp:
    """仿生灵巧手控制 GUI"""

    # 主题颜色
    BG_DARK = "#1e1e2e"
    BG_PANEL = "#2b2b3d"
    BG_CARD = "#353550"
    FG_TEXT = "#e0e0e0"
    FG_DIM = "#8888aa"
    FG_ACCENT = "#7aa2f7"
    FG_GREEN = "#9ece6a"
    FG_RED = "#f7768e"
    FG_YELLOW = "#e0af68"
    BTN_BG = "#4a4a6a"
    BTN_ACTIVE = "#5a5a7a"

    # 手指颜色
    FINGER_COLORS = {
        "thumb": "#f7768e",
        "index": "#ff9e64",
        "middle": "#e0af68",
        "ring": "#9ece6a",
        "pinky": "#7aa2f7",
    }

    def __init__(self, root):
        self.root = root
        self.root.title("仿生灵巧手控制器")
        self.root.geometry("1200x680")
        self.root.minsize(1000, 580)
        self.root.configure(bg=self.BG_DARK)

        # 数据
        self.hand = None
        self._suppress = False  # 防止刷新时触发写入
        self._slider_vars = {}  # (finger, idx) -> DoubleVar
        self._angle_labels = {}  # (finger, idx) -> Label
        self._servo_labels = {}  # (finger, idx) -> Label
        self._scale_widgets = {}  # (finger, idx) -> Scale widget
        self._cal_config = None  # 加载校准后的 config

        # 预加载校准数据中的角度范围
        self._cal_angle_ranges = self._load_angle_ranges()

        # 构建界面
        self._build_ui()

        # 自动连接
        self.root.after(300, self._auto_connect)

    # ──────────────────── 预加载校准范围 ────────────────────

    def _load_angle_ranges(self):
        """从 calibration.json 预加载角度范围（界面构建前使用）"""
        ranges = {}  # (finger, idx) -> (angle_min, angle_max)
        try:
            with open(CALIBRATION_FILE, "r", encoding="utf-8") as f:
                cal = json.load(f)
            for finger, joints in cal.items():
                for i, j in enumerate(joints):
                    ranges[(finger, i)] = (
                        j.get("angle_min", 0),
                        j.get("angle_max", 90)
                    )
        except Exception:
            pass
        return ranges

    def _get_angle_range(self, finger, idx, jcfg):
        """获取关节角度范围：优先使用校准数据，否则使用 jcfg 默认值"""
        if (finger, idx) in self._cal_angle_ranges:
            return self._cal_angle_ranges[(finger, idx)]
        return jcfg.get("angle_min", 0), jcfg.get("angle_max", 90)

    # ──────────────────── 连接 ────────────────────

    def _auto_connect(self):
        self._log("正在连接舵机控制器 (COM8, 1000000)...")
        threading.Thread(target=self._connect_thread, daemon=True).start()

    def _connect_thread(self):
        try:
            self.hand = HandController(port="COM8", baudrate=1000000)
            self.hand.open()
            # 加载校准数据
            if os.path.exists(CALIBRATION_FILE):
                self.hand.load_calibration(CALIBRATION_FILE)
                self._cal_config = self.hand.config
                self.root.after(0, lambda: self._log(
                    f"✓ 连接成功，已加载校准数据 ({CALIBRATION_FILE})",
                    self.FG_GREEN))
            else:
                self._cal_config = self.hand.config
                self.root.after(0, lambda: self._log(
                    "✓ 连接成功（未找到校准文件，使用默认参数）",
                    self.FG_YELLOW))

            # 刷新滑块到当前位置
            self.root.after(0, self._refresh_all)

        except Exception as e:
            self.root.after(0, lambda: self._log(
                f"✗ 连接失败: {e}", self.FG_RED))
            self.root.after(0, lambda: self.hand is None)

    def _reconnect(self):
        if self.hand:
            try:
                self.hand.close()
            except Exception:
                pass
        self._auto_connect()

    # ──────────────────── 日志 ────────────────────

    def _log(self, msg, color=None):
        self.log_text.configure(state=tk.NORMAL)
        tag = None
        if color:
            tag = f"c_{color.replace('#','')}"
            self.log_text.tag_configure(tag, foreground=color)
        self.log_text.insert(tk.END, msg + "\n", tag)
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    # ──────────────────── 界面构建 ────────────────────

    def _build_ui(self):
        # ── 顶部工具栏 ──
        toolbar = tk.Frame(self.root, bg=self.BG_PANEL, height=42)
        toolbar.pack(fill=tk.X)
        toolbar.pack_propagate(False)

        tk.Label(
            toolbar, text="  🤖 仿生灵巧手控制器",
            font=("Microsoft YaHei", 13, "bold"),
            fg=self.FG_ACCENT, bg=self.BG_PANEL
        ).pack(side=tk.LEFT, padx=10)

        btn_s = {"font": ("Microsoft YaHei", 9), "bg": self.BTN_BG,
                 "fg": self.FG_TEXT, "activebackground": self.BTN_ACTIVE,
                 "relief": tk.FLAT, "padx": 10, "pady": 3, "cursor": "hand2"}

        tk.Button(toolbar, text="🔄 重连", command=self._reconnect, **btn_s
                  ).pack(side=tk.RIGHT, padx=5, pady=5)
        tk.Button(toolbar, text="📥 刷新读取", command=self._refresh_all_click, **btn_s
                  ).pack(side=tk.RIGHT, padx=5, pady=5)

        # ── 速度/预设栏 ──
        ctrl_frame = tk.Frame(self.root, bg=self.BG_PANEL)
        ctrl_frame.pack(fill=tk.X, padx=5, pady=(5, 0))

        # 速度控制
        speed_frame = tk.Frame(ctrl_frame, bg=self.BG_PANEL)
        speed_frame.pack(side=tk.LEFT, padx=10, pady=5)

        tk.Label(speed_frame, text="速度:", font=("Microsoft YaHei", 9),
                 fg=self.FG_DIM, bg=self.BG_PANEL).pack(side=tk.LEFT)
        self.speed_var = tk.IntVar(value=100)
        tk.Scale(speed_frame, from_=10, to=500, orient=tk.HORIZONTAL,
                 variable=self.speed_var, bg=self.BG_PANEL, fg=self.FG_TEXT,
                 troughcolor=self.BG_CARD, highlightthickness=0,
                 font=("Consolas", 8), length=120).pack(side=tk.LEFT, padx=5)

        tk.Label(speed_frame, text="  加速度:", font=("Microsoft YaHei", 9),
                 fg=self.FG_DIM, bg=self.BG_PANEL).pack(side=tk.LEFT)
        self.accel_var = tk.IntVar(value=50)
        tk.Scale(speed_frame, from_=10, to=200, orient=tk.HORIZONTAL,
                 variable=self.accel_var, bg=self.BG_PANEL, fg=self.FG_TEXT,
                 troughcolor=self.BG_CARD, highlightthickness=0,
                 font=("Consolas", 8), length=120).pack(side=tk.LEFT, padx=5)

        # 预设手势按钮
        gesture_frame = tk.Frame(ctrl_frame, bg=self.BG_PANEL)
        gesture_frame.pack(side=tk.RIGHT, padx=10, pady=5)

        gestures = [
            ("✋ 张开", self._gesture_open),
            ("✊ 握拳", self._gesture_close),
            ("🤏 捏合", self._gesture_pinch),
            ("✌️ V手势", self._gesture_peace),
            ("☝️ 指向", self._gesture_point),
            ("👌 OK", self._gesture_ok),
        ]

        for text, cmd in gestures:
            tk.Button(
                gesture_frame, text=text, command=cmd,
                font=("Microsoft YaHei", 9), bg=self.BTN_BG,
                fg=self.FG_TEXT, activebackground=self.BTN_ACTIVE,
                activeforeground=self.FG_TEXT, relief=tk.FLAT,
                padx=10, pady=3, cursor="hand2"
            ).pack(side=tk.LEFT, padx=3)

        # ── 手指控制区 ──
        fingers_frame = tk.Frame(self.root, bg=self.BG_DARK)
        fingers_frame.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # 为每根手指创建一列
        for col, finger in enumerate(FINGER_NAMES):
            if finger not in JOINT_CONFIG:
                continue
            joints = JOINT_CONFIG[finger]

            color = self.FINGER_COLORS.get(finger, self.FG_ACCENT)

            # 手指分组框
            group = tk.LabelFrame(
                fingers_frame, text=f"  {finger.upper()}  ",
                font=("Microsoft YaHei", 11, "bold"),
                fg=color, bg=self.BG_DARK, labelanchor="n",
                bd=1, relief=tk.GROOVE
            )
            group.grid(row=0, column=col, padx=4, pady=4, sticky="nsew")
            fingers_frame.columnconfigure(col, weight=1)

            for i, jcfg in enumerate(joints):
                self._build_joint_card(group, finger, i, jcfg, color)

        # ── 底部日志 ──
        log_frame = tk.Frame(self.root, bg=self.BG_PANEL)
        log_frame.pack(fill=tk.X, padx=5, pady=(0, 5))

        self.log_text = scrolledtext.ScrolledText(
            log_frame, height=5, bg="#1a1a2a", fg=self.FG_TEXT,
            font=("Consolas", 9), relief=tk.FLAT, state=tk.DISABLED,
            insertbackground=self.FG_TEXT, wrap=tk.WORD
        )
        self.log_text.pack(fill=tk.X, padx=5, pady=5)

    def _build_joint_card(self, parent, finger, idx, jcfg, color):
        """构建单个关节的控制卡片"""
        name = jcfg.get("name", f"J{idx}")
        servo_id = jcfg["servo_id"]
        # 使用校准数据中的角度范围
        angle_min, angle_max = self._get_angle_range(finger, idx, jcfg)

        # 卡片容器
        card = tk.Frame(parent, bg=self.BG_CARD, bd=1, relief=tk.GROOVE)
        card.pack(fill=tk.X, padx=5, pady=3)

        # 顶行：名称 + ID + 角度范围
        top_row = tk.Frame(card, bg=self.BG_CARD)
        top_row.pack(fill=tk.X, padx=5, pady=(4, 0))

        tk.Label(
            top_row, text=f"{name}",
            font=("Microsoft YaHei", 9, "bold"),
            fg=color, bg=self.BG_CARD, anchor="w"
        ).pack(side=tk.LEFT)

        tk.Label(
            top_row, text=f"ID:{servo_id}",
            font=("Consolas", 8),
            fg=self.FG_DIM, bg=self.BG_CARD
        ).pack(side=tk.LEFT, padx=8)

        range_text = f"[{angle_min:.0f}°~{angle_max:.0f}°]"
        tk.Label(
            top_row, text=range_text,
            font=("Consolas", 8),
            fg=self.FG_DIM, bg=self.BG_CARD
        ).pack(side=tk.RIGHT)

        # 滑块行
        slider_row = tk.Frame(card, bg=self.BG_CARD)
        slider_row.pack(fill=tk.X, padx=5, pady=2)

        var = tk.DoubleVar(value=0.0)
        self._slider_vars[(finger, idx)] = var

        # 角度精度：0.5 度
        scale = tk.Scale(
            slider_row, variable=var,
            from_=angle_min, to=angle_max,
            orient=tk.HORIZONTAL, resolution=0.5,
            bg=self.BG_CARD, fg=self.FG_TEXT,
            troughcolor="#555577", highlightthickness=0,
            sliderrelief=tk.FLAT, font=("Consolas", 8),
            length=180, showvalue=False,
            command=lambda val, f=finger, i=idx: self._on_slider(f, i)
        )
        scale.pack(side=tk.LEFT, fill=tk.X, expand=True)
        self._scale_widgets[(finger, idx)] = scale

        # 底行：当前角度 + 舵机位置
        bot_row = tk.Frame(card, bg=self.BG_CARD)
        bot_row.pack(fill=tk.X, padx=5, pady=(0, 4))

        angle_lbl = tk.Label(
            bot_row, text="0.0°",
            font=("Consolas", 10, "bold"),
            fg=self.FG_YELLOW, bg=self.BG_CARD, width=7, anchor="e"
        )
        angle_lbl.pack(side=tk.LEFT)
        self._angle_labels[(finger, idx)] = angle_lbl

        servo_lbl = tk.Label(
            bot_row, text="→ servo: ---",
            font=("Consolas", 8),
            fg=self.FG_DIM, bg=self.BG_CARD
        )
        servo_lbl.pack(side=tk.LEFT, padx=8)
        self._servo_labels[(finger, idx)] = servo_lbl

    # ──────────────────── 滑块回调 ────────────────────

    def _on_slider(self, finger, idx):
        """滑块变化 → 发送角度指令"""
        if self._suppress or not self.hand or not self.hand._is_open:
            return

        var = self._slider_vars.get((finger, idx))
        if var is None:
            return

        angle = var.get()

        # 更新显示
        jcfg = self.hand.config[finger][idx]
        servo_pos = self.hand.angle_to_servo(angle, jcfg)
        servo_pos = self.hand._clamp_servo(servo_pos, jcfg)

        self._angle_labels[(finger, idx)].configure(text=f"{angle:.1f}°")
        self._servo_labels[(finger, idx)].configure(
            text=f"→ servo: {int(round(servo_pos))}")

        # 发送到舵机
        threading.Thread(
            target=self._send_angle_thread,
            args=(finger, idx, angle),
            daemon=True
        ).start()

    def _send_angle_thread(self, finger, idx, angle):
        """后台线程发送角度指令"""
        try:
            speed = self.speed_var.get()
            accel = self.accel_var.get()
            self.hand.set_joint_angle(finger, idx, angle,
                                       speed=speed, acceleration=accel)
        except Exception as e:
            self.root.after(0, lambda: self._log(
                f"⚠ 发送失败 [{finger} J{idx}]: {e}", self.FG_RED))

    # ──────────────────── 刷新读取 ────────────────────

    def _refresh_all_click(self):
        """按钮点击刷新"""
        if not self.hand or not self.hand._is_open:
            self._log("⚠ 未连接", self.FG_RED)
            return
        self._log("正在读取所有关节位置...")
        threading.Thread(target=self._refresh_thread, daemon=True).start()

    def _refresh_all(self):
        """内部刷新（已在主线程或 after 中调用）"""
        if not self.hand or not self.hand._is_open:
            return
        threading.Thread(target=self._refresh_thread, daemon=True).start()

    def _refresh_thread(self):
        """后台线程读取所有关节"""
        self._suppress = True

        for finger in FINGER_NAMES:
            if finger not in self.hand.config:
                continue
            for i, jcfg in enumerate(self.hand.config[finger]):
                handler = self.hand._get_handler(jcfg)
                pos, comm_result, error = handler.ReadPos(jcfg["servo_id"])

                if comm_result == 0:
                    angle = self.hand.servo_to_angle(pos, jcfg)
                    # 更新滑块和标签
                    self.root.after(0, lambda f=finger, idx=i, a=angle, p=pos:
                        self._update_display(f, idx, a, p))

        self._suppress = False
        self.root.after(0, lambda: self._log("✓ 已刷新", self.FG_GREEN))

    def _update_display(self, finger, idx, angle, servo_pos):
        """更新单个关节的显示"""
        key = (finger, idx)
        if key in self._slider_vars:
            self._slider_vars[key].set(round(angle, 1))
        if key in self._angle_labels:
            self._angle_labels[key].configure(text=f"{angle:.1f}°")
        if key in self._servo_labels:
            self._servo_labels[key].configure(
                text=f"→ servo: {servo_pos}")

    # ──────────────────── 预设手势 ────────────────────

    def _get_mid_angles(self):
        """获取每个关节的中间角度（angle_min 和 angle_max 的中点）"""
        result = {}
        for finger in FINGER_NAMES:
            if finger not in self.hand.config:
                continue
            joints = self.hand.config[finger]
            result[finger] = []
            for jcfg in joints:
                mid = (jcfg["angle_min"] + jcfg["angle_max"]) / 2
                result[finger].append(round(mid, 1))
        return result

    def _get_zero_angles(self):
        """所有关节 0°（如果在范围内）"""
        result = {}
        for finger in FINGER_NAMES:
            if finger not in self.hand.config:
                continue
            joints = self.hand.config[finger]
            result[finger] = []
            for jcfg in joints:
                # 0° 可能不在范围内，取中间值
                zero = 0.0
                if zero < jcfg["angle_min"] or zero > jcfg["angle_max"]:
                    zero = (jcfg["angle_min"] + jcfg["angle_max"]) / 2
                result[finger].append(round(zero, 1))
        return result

    def _get_max_angles(self):
        """所有关节最大角度"""
        result = {}
        for finger in FINGER_NAMES:
            if finger not in self.hand.config:
                continue
            joints = self.hand.config[finger]
            result[finger] = []
            for jcfg in joints:
                result[finger].append(round(jcfg["angle_max"], 1))
        return result

    def _apply_gesture(self, angles_dict):
        """应用手势"""
        if not self.hand or not self.hand._is_open:
            self._log("⚠ 未连接", self.FG_RED)
            return

        self._log(f"执行手势...")
        threading.Thread(
            target=self._gesture_thread, args=(angles_dict,), daemon=True
        ).start()

    def _gesture_thread(self, angles_dict):
        speed = self.speed_var.get()
        accel = self.accel_var.get()

        # 逐关节发送
        for finger, angles in angles_dict.items():
            if finger not in self.hand.config:
                continue
            for i, angle in enumerate(angles):
                try:
                    self.hand.set_joint_angle(finger, i, angle,
                                               speed=speed, acceleration=accel)
                except Exception as e:
                    self.root.after(0, lambda f=finger, idx=i, err=e:
                        self._log(f"⚠ [{f} J{idx}]: {err}", self.FG_RED))

        # 等一下再刷新显示
        time.sleep(0.5)
        self.root.after(0, self._update_sliders_from_angles, angles_dict)
        self.root.after(0, lambda: self._log("✓ 手势完成", self.FG_GREEN))

    def _update_sliders_from_angles(self, angles_dict):
        """更新所有滑块到指定角度"""
        self._suppress = True
        for finger, angles in angles_dict.items():
            for i, angle in enumerate(angles):
                key = (finger, i)
                jcfg = self.hand.config[finger][i]
                angle = max(jcfg["angle_min"], min(jcfg["angle_max"], angle))
                servo_pos = self.hand.angle_to_servo(angle, jcfg)
                servo_pos = self.hand._clamp_servo(servo_pos, jcfg)
                if key in self._slider_vars:
                    self._slider_vars[key].set(round(angle, 1))
                if key in self._angle_labels:
                    self._angle_labels[key].configure(text=f"{angle:.1f}°")
                if key in self._servo_labels:
                    self._servo_labels[key].configure(
                        text=f"→ servo: {int(round(servo_pos))}")
        self._suppress = False

    # ─── 具体手势 ───

    def _gesture_open(self):
        """张开手掌"""
        angles = {}
        for finger in FINGER_NAMES:
            if finger not in self.hand.config:
                continue
            joints = self.hand.config[finger]
            angles[finger] = []
            for jcfg in joints:
                # 取角度范围中靠近 0 的一端
                a_min, a_max = jcfg["angle_min"], jcfg["angle_max"]
                if a_min <= 0 <= a_max:
                    angles[finger].append(0.0)
                else:
                    # 取绝对值较小的端
                    if abs(a_min) < abs(a_max):
                        angles[finger].append(round(a_min, 1))
                    else:
                        angles[finger].append(round(a_max, 1))
        self._log("👉 张开手掌")
        self._apply_gesture(angles)

    def _gesture_close(self):
        """握拳"""
        angles = {}
        for finger in FINGER_NAMES:
            if finger not in self.hand.config:
                continue
            joints = self.hand.config[finger]
            angles[finger] = []
            for jcfg in joints:
                # 弯曲到最大角度
                angles[finger].append(round(jcfg["angle_max"], 1))
        self._log("👉 握拳")
        self._apply_gesture(angles)

    def _gesture_pinch(self):
        """捏合"""
        if not self.hand:
            return
        angles = {}
        for finger in FINGER_NAMES:
            if finger not in self.hand.config:
                continue
            joints = self.hand.config[finger]
            angles[finger] = []
            for jcfg in joints:
                if finger in ("thumb", "index"):
                    # 弯曲到 70% 范围
                    span = jcfg["angle_max"] - jcfg["angle_min"]
                    a = jcfg["angle_min"] + span * 0.7
                    angles[finger].append(round(a, 1))
                else:
                    # 其他手指伸直
                    a_min, a_max = jcfg["angle_min"], jcfg["angle_max"]
                    if a_min <= 0 <= a_max:
                        angles[finger].append(0.0)
                    else:
                        angles[finger].append(round(a_min, 1))
        self._log("👉 捏合")
        self._apply_gesture(angles)

    def _gesture_peace(self):
        """V 手势"""
        if not self.hand:
            return
        angles = {}
        for finger in FINGER_NAMES:
            if finger not in self.hand.config:
                continue
            joints = self.hand.config[finger]
            angles[finger] = []
            for jcfg in joints:
                if finger in ("index", "middle"):
                    a_min, a_max = jcfg["angle_min"], jcfg["angle_max"]
                    if a_min <= 0 <= a_max:
                        angles[finger].append(0.0)
                    else:
                        angles[finger].append(round(a_min, 1))
                else:
                    angles[finger].append(round(jcfg["angle_max"], 1))
        self._log("👉 V 手势")
        self._apply_gesture(angles)

    def _gesture_point(self):
        """指向"""
        if not self.hand:
            return
        angles = {}
        for finger in FINGER_NAMES:
            if finger not in self.hand.config:
                continue
            joints = self.hand.config[finger]
            angles[finger] = []
            for jcfg in joints:
                if finger == "index":
                    a_min, a_max = jcfg["angle_min"], jcfg["angle_max"]
                    if a_min <= 0 <= a_max:
                        angles[finger].append(0.0)
                    else:
                        angles[finger].append(round(a_min, 1))
                else:
                    angles[finger].append(round(jcfg["angle_max"], 1))
        self._log("👉 指向")
        self._apply_gesture(angles)

    def _gesture_ok(self):
        """OK 手势"""
        if not self.hand:
            return
        angles = {}
        for finger in FINGER_NAMES:
            if finger not in self.hand.config:
                continue
            joints = self.hand.config[finger]
            angles[finger] = []
            for jcfg in joints:
                if finger in ("thumb", "index"):
                    span = jcfg["angle_max"] - jcfg["angle_min"]
                    a = jcfg["angle_min"] + span * 0.6
                    angles[finger].append(round(a, 1))
                else:
                    a_min, a_max = jcfg["angle_min"], jcfg["angle_max"]
                    if a_min <= 0 <= a_max:
                        angles[finger].append(0.0)
                    else:
                        angles[finger].append(round(a_min, 1))
        self._log("👉 OK 手势")
        self._apply_gesture(angles)

    # ──────────────────── 关闭 ────────────────────

    def on_closing(self):
        if self.hand:
            try:
                self.hand.close()
            except Exception:
                pass
        self.root.destroy()

    def run(self):
        self.root.mainloop()


def main():
    root = tk.Tk()
    app = HandControlApp(root)
    root.protocol("WM_DELETE_WINDOW", app.on_closing)
    app.run()


if __name__ == "__main__":
    main()