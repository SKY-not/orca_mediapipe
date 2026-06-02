#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
仿生灵巧手校准程序 — GUI 版本
=============================
使用 tkinter 提供可视化校准界面

功能：
  - 舵机范围检测（滑块 + 按钮）
  - 两点标定（驱动 + 角度输入 + 自动计算）
  - 校准数据保存/加载
  - 安全约束

使用方法：
    python calibrate_gui.py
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

# 校准数据文件路径
CALIBRATION_FILE = os.path.join(PROJECT_ROOT, "calibration.json")


# ============================================================
# 舵机底层操作（线程安全版）
# ============================================================
def move_servo_raw(hand, jcfg, position, speed=20):
    """直接发送舵机位置"""
    servo_id = jcfg["servo_id"]
    handler = hand._get_handler(jcfg)
    position = int(round(position))
    if jcfg["type"] == "hls":
        comm_result, error = handler.WritePosEx(servo_id, position, speed, 50, 500)
    else:
        comm_result, error = handler.WritePosEx(servo_id, position, speed, 50)
    return comm_result == 0 and error == 0


def read_servo_raw(hand, jcfg):
    """直接读取舵机位置"""
    servo_id = jcfg["servo_id"]
    handler = hand._get_handler(jcfg)
    pos, comm_result, error = handler.ReadPos(servo_id)
    if comm_result != 0:
        return None
    return pos


# ============================================================
# GUI 应用
# ============================================================
class CalibrateApp:
    """校准 GUI 应用"""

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

    def __init__(self, root):
        self.root = root
        self.root.title("仿生灵巧手校准工具 v2.0")
        self.root.geometry("1100x750")
        self.root.minsize(950, 650)
        self.root.configure(bg=self.BG_DARK)

        # 数据
        self.hand = None
        self.cal_data = self._load_json(CALIBRATION_FILE)
        self._selected_joint = None  # (finger, joint_idx)

        # 构建界面
        self._build_ui()

        # 自动连接
        self.root.after(500, self._auto_connect)

    # ──────────────────── JSON 读写 ────────────────────

    @staticmethod
    def _load_json(path):
        if not os.path.exists(path):
            return {}
        try:
            with open(path, "r", encoding="utf-8") as f:
                return json.load(f)
        except Exception:
            return {}

    @staticmethod
    def _save_json(data, path):
        with open(path, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2, ensure_ascii=False)

    # ──────────────────── 日志 ────────────────────

    def _log(self, msg, color=None):
        """向日志区输出消息"""
        self.log_text.configure(state=tk.NORMAL)
        tag = None
        if color:
            tag = f"c_{color}"
            self.log_text.tag_configure(tag, foreground=color)
        prefix = ""
        self.log_text.insert(tk.END, prefix + msg + "\n", tag)
        self.log_text.see(tk.END)
        self.log_text.configure(state=tk.DISABLED)

    # ──────────────────── 连接 ────────────────────

    def _auto_connect(self):
        """自动连接舵机"""
        self._log("正在连接舵机控制器 (COM7, 1000000)...")
        threading.Thread(target=self._connect_thread, daemon=True).start()

    def _connect_thread(self):
        try:
            self.hand = HandController(port="COM7", baudrate=1000000)
            self.hand.open()
            if self.cal_data:
                self.hand.load_calibration(CALIBRATION_FILE)
            self.root.after(0, lambda: self._log("✓ 连接成功", self.FG_GREEN))
            self.root.after(0, self._refresh_status)
        except Exception as e:
            self.root.after(0, lambda: self._log(f"✗ 连接失败: {e}", self.FG_RED))

    def _reconnect(self):
        """重新连接"""
        if self.hand:
            try:
                self.hand.close()
            except Exception:
                pass
        self._auto_connect()

    # ──────────────────── 界面构建 ────────────────────

    def _build_ui(self):
        # ── 顶部工具栏 ──
        toolbar = tk.Frame(self.root, bg=self.BG_PANEL, height=40)
        toolbar.pack(fill=tk.X, padx=0, pady=0)
        toolbar.pack_propagate(False)

        tk.Label(
            toolbar, text="  仿生灵巧手校准工具",
            font=("Microsoft YaHei", 13, "bold"),
            fg=self.FG_ACCENT, bg=self.BG_PANEL
        ).pack(side=tk.LEFT, padx=10)

        btn_style = {"font": ("Microsoft YaHei", 9), "bg": self.BTN_BG,
                     "fg": self.FG_TEXT, "activebackground": self.BTN_ACTIVE,
                     "activeforeground": self.FG_TEXT, "relief": tk.FLAT,
                     "padx": 12, "pady": 3, "cursor": "hand2"}

        tk.Button(toolbar, text="💾 保存", command=self._save_cal, **btn_style).pack(side=tk.RIGHT, padx=5, pady=5)
        tk.Button(toolbar, text="📂 加载", command=self._load_cal, **btn_style).pack(side=tk.RIGHT, padx=5, pady=5)
        tk.Button(toolbar, text="🔄 重连", command=self._reconnect, **btn_style).pack(side=tk.RIGHT, padx=5, pady=5)
        tk.Button(toolbar, text="📡 Ping", command=self._ping_all, **btn_style).pack(side=tk.RIGHT, padx=5, pady=5)

        # ── 主内容区 ──
        content = tk.PanedWindow(self.root, orient=tk.HORIZONTAL,
                                  bg=self.BG_DARK, sashwidth=4,
                                  sashrelief=tk.FLAT)
        content.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        # 左侧面板
        left_frame = tk.Frame(content, bg=self.BG_PANEL, width=260)
        content.add(left_frame, minsize=240, width=260)

        # 右侧面板
        right_frame = tk.Frame(content, bg=self.BG_DARK)
        content.add(right_frame, minsize=500)

        self._build_left_panel(left_frame)
        self._build_right_panel(right_frame)

        # ── 底部日志 ──
        log_frame = tk.Frame(self.root, bg=self.BG_PANEL)
        log_frame.pack(fill=tk.X, padx=5, pady=(0, 5))

        tk.Label(log_frame, text="  日志", font=("Microsoft YaHei", 9, "bold"),
                 fg=self.FG_DIM, bg=self.BG_PANEL, anchor="w").pack(fill=tk.X)

        self.log_text = scrolledtext.ScrolledText(
            log_frame, height=7, bg="#1a1a2a", fg=self.FG_TEXT,
            font=("Consolas", 9), relief=tk.FLAT, state=tk.DISABLED,
            insertbackground=self.FG_TEXT, wrap=tk.WORD
        )
        self.log_text.pack(fill=tk.X, padx=5, pady=(0, 5))

    # ─── 左侧面板 ───

    def _build_left_panel(self, parent):
        # 标题
        tk.Label(
            parent, text="  关节列表",
            font=("Microsoft YaHei", 11, "bold"),
            fg=self.FG_TEXT, bg=self.BG_PANEL, anchor="w"
        ).pack(fill=tk.X, padx=10, pady=(10, 5))

        # 可滚动的关节列表
        list_container = tk.Frame(parent, bg=self.BG_PANEL)
        list_container.pack(fill=tk.BOTH, expand=True, padx=5, pady=5)

        canvas = tk.Canvas(list_container, bg=self.BG_PANEL, highlightthickness=0)
        scrollbar = ttk.Scrollbar(list_container, orient=tk.VERTICAL, command=canvas.yview)
        self.joint_list_frame = tk.Frame(canvas, bg=self.BG_PANEL)

        self.joint_list_frame.bind(
            "<Configure>",
            lambda e: canvas.configure(scrollregion=canvas.bbox("all"))
        )

        canvas.create_window((0, 0), window=self.joint_list_frame, anchor="nw")
        canvas.configure(yscrollcommand=scrollbar.set)

        canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)
        scrollbar.pack(side=tk.RIGHT, fill=tk.Y)

        # 鼠标滚轮绑定
        def _on_mousewheel(event):
            canvas.yview_scroll(int(-1 * (event.delta / 120)), "units")
        canvas.bind_all("<MouseWheel>", _on_mousewheel)

        # 填充关节列表
        self.joint_buttons = {}
        self.status_labels = {}
        for finger in FINGER_NAMES:
            if finger not in JOINT_CONFIG:
                continue
            joints = JOINT_CONFIG[finger]

            # 手指标题
            tk.Label(
                self.joint_list_frame,
                text=f"  {finger.upper()}",
                font=("Microsoft YaHei", 10, "bold"),
                fg=self.FG_ACCENT, bg=self.BG_PANEL, anchor="w"
            ).pack(fill=tk.X, padx=5, pady=(8, 2))

            for i, jcfg in enumerate(joints):
                row = tk.Frame(self.joint_list_frame, bg=self.BG_CARD, cursor="hand2")
                row.pack(fill=tk.X, padx=8, pady=1)

                # 状态图标
                status_lbl = tk.Label(
                    row, text="○", font=("Consolas", 11),
                    fg=self.FG_DIM, bg=self.BG_CARD, width=2
                )
                status_lbl.pack(side=tk.LEFT, padx=(5, 0))
                self.status_labels[(finger, i)] = status_lbl

                # 按钮文本
                btn = tk.Label(
                    row,
                    text=f" {jcfg.get('name', f'J{i}')}  (ID:{jcfg['servo_id']})",
                    font=("Microsoft YaHei", 9),
                    fg=self.FG_TEXT, bg=self.BG_CARD, anchor="w"
                )
                btn.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=3, pady=4)

                self.joint_buttons[(finger, i)] = row

                # 绑定点击
                for widget in (row, status_lbl, btn):
                    widget.bind("<Button-1>", lambda e, f=finger, idx=i: self._select_joint(f, idx))
                    widget.bind("<Enter>", lambda e, r=row: r.configure(bg="#454570"))
                    widget.bind("<Leave>", lambda e, r=row, f=finger, idx=i:
                                r.configure(bg=self._get_selection_bg(f, idx)))

    def _get_selection_bg(self, finger, idx):
        if self._selected_joint == (finger, idx):
            return self.FG_ACCENT
        return self.BG_CARD

    # ─── 右侧面板 ───

    def _build_right_panel(self, parent):
        # ── 信息栏 ──
        info_frame = tk.Frame(parent, bg=self.BG_PANEL)
        info_frame.pack(fill=tk.X, pady=(0, 5))

        self.info_label = tk.Label(
            info_frame,
            text="  请在左侧选择一个关节",
            font=("Microsoft YaHei", 11),
            fg=self.FG_DIM, bg=self.BG_PANEL, anchor="w"
        )
        self.info_label.pack(fill=tk.X, padx=10, pady=8)

        # ── 操作区域（使用 Notebook 分页）──
        style = ttk.Style()
        style.theme_use('default')
        style.configure('TNotebook', background=self.BG_DARK, borderwidth=0)
        style.configure('TNotebook.Tab', background=self.BG_CARD,
                         foreground=self.FG_TEXT, padding=[12, 4],
                         font=("Microsoft YaHei", 9))
        style.map('TNotebook.Tab',
                   background=[('selected', self.FG_ACCENT)],
                   foreground=[('selected', '#ffffff')])

        notebook = ttk.Notebook(parent, style='TNotebook')
        notebook.pack(fill=tk.BOTH, expand=True)

        # Tab 1: 范围检测
        tab_range = tk.Frame(notebook, bg=self.BG_DARK)
        notebook.add(tab_range, text="  舵机范围检测  ")
        self._build_range_tab(tab_range)

        # Tab 2: 两点标定
        tab_cal = tk.Frame(notebook, bg=self.BG_DARK)
        notebook.add(tab_cal, text="  两点标定  ")
        self._build_calibrate_tab(tab_cal)

        # Tab 3: 校准结果
        tab_result = tk.Frame(notebook, bg=self.BG_DARK)
        notebook.add(tab_result, text="  校准结果  ")
        self._build_result_tab(tab_result)

        self.notebook = notebook

    # ────── Tab: 范围检测 ──────

    def _build_range_tab(self, parent):
        # 滑块区
        slider_frame = tk.LabelFrame(
            parent, text="  舵机位置控制  ",
            font=("Microsoft YaHei", 10, "bold"),
            fg=self.FG_ACCENT, bg=self.BG_DARK, labelanchor="nw"
        )
        slider_frame.pack(fill=tk.X, padx=15, pady=10)

        # 当前位置显示
        pos_row = tk.Frame(slider_frame, bg=self.BG_DARK)
        pos_row.pack(fill=tk.X, padx=10, pady=(10, 5))

        tk.Label(pos_row, text="当前舵机位置:", font=("Microsoft YaHei", 10),
                 fg=self.FG_TEXT, bg=self.BG_DARK).pack(side=tk.LEFT)

        self.pos_var = tk.StringVar(value="--")
        tk.Label(pos_row, textvariable=self.pos_var, font=("Consolas", 14, "bold"),
                 fg=self.FG_YELLOW, bg=self.BG_DARK).pack(side=tk.LEFT, padx=10)

        tk.Button(pos_row, text="读取位置", font=("Microsoft YaHei", 9),
                  bg=self.BTN_BG, fg=self.FG_TEXT, relief=tk.FLAT, padx=10,
                  command=self._read_pos).pack(side=tk.RIGHT, padx=5)

        # 滑块
        self.servo_slider = tk.Scale(
            slider_frame, from_=0, to=4095, orient=tk.HORIZONTAL,
            bg=self.BG_DARK, fg=self.FG_TEXT, troughcolor=self.BG_CARD,
            highlightthickness=0, font=("Consolas", 9), length=500,
            command=self._on_slider_move
        )
        self.servo_slider.pack(fill=tk.X, padx=10, pady=5)

        # 微调按钮
        adj_row = tk.Frame(slider_frame, bg=self.BG_DARK)
        adj_row.pack(fill=tk.X, padx=10, pady=(5, 10))

        btn_s = {"font": ("Microsoft YaHei", 10), "bg": self.BTN_BG,
                 "fg": self.FG_TEXT, "activebackground": self.BTN_ACTIVE,
                 "relief": tk.FLAT, "width": 6, "cursor": "hand2"}

        tk.Button(adj_row, text="-100", command=lambda: self._adjust(-100), **btn_s).pack(side=tk.LEFT, padx=3)
        tk.Button(adj_row, text="-10", command=lambda: self._adjust(-10), **btn_s).pack(side=tk.LEFT, padx=3)
        tk.Button(adj_row, text="-1", command=lambda: self._adjust(-1), **btn_s).pack(side=tk.LEFT, padx=3)
        tk.Button(adj_row, text="+1", command=lambda: self._adjust(1), **btn_s).pack(side=tk.LEFT, padx=3)
        tk.Button(adj_row, text="+10", command=lambda: self._adjust(10), **btn_s).pack(side=tk.LEFT, padx=3)
        tk.Button(adj_row, text="+100", command=lambda: self._adjust(100), **btn_s).pack(side=tk.LEFT, padx=3)

        # 速度控制
        speed_row = tk.Frame(slider_frame, bg=self.BG_DARK)
        speed_row.pack(fill=tk.X, padx=10, pady=(0, 10))
        tk.Label(speed_row, text="速度:", font=("Microsoft YaHei", 9),
                 fg=self.FG_DIM, bg=self.BG_DARK).pack(side=tk.LEFT)
        self.speed_var = tk.IntVar(value=20)
        tk.Scale(speed_row, from_=5, to=200, orient=tk.HORIZONTAL,
                 variable=self.speed_var, bg=self.BG_DARK, fg=self.FG_TEXT,
                 troughcolor=self.BG_CARD, highlightthickness=0,
                 font=("Consolas", 8), length=200).pack(side=tk.LEFT, padx=10)

        # 范围设定区
        range_frame = tk.LabelFrame(
            parent, text="  设定舵机范围  ",
            font=("Microsoft YaHei", 10, "bold"),
            fg=self.FG_ACCENT, bg=self.BG_DARK, labelanchor="nw"
        )
        range_frame.pack(fill=tk.X, padx=15, pady=10)

        range_row = tk.Frame(range_frame, bg=self.BG_DARK)
        range_row.pack(fill=tk.X, padx=10, pady=10)

        tk.Label(range_row, text="Min:", font=("Microsoft YaHei", 10),
                 fg=self.FG_TEXT, bg=self.BG_DARK).pack(side=tk.LEFT)
        self.range_min_var = tk.StringVar(value="")
        tk.Entry(range_row, textvariable=self.range_min_var, width=8,
                 font=("Consolas", 11), bg=self.BG_CARD, fg=self.FG_TEXT,
                 insertbackground=self.FG_TEXT, relief=tk.FLAT).pack(side=tk.LEFT, padx=(5, 20))

        tk.Label(range_row, text="Max:", font=("Microsoft YaHei", 10),
                 fg=self.FG_TEXT, bg=self.BG_DARK).pack(side=tk.LEFT)
        self.range_max_var = tk.StringVar(value="")
        tk.Entry(range_row, textvariable=self.range_max_var, width=8,
                 font=("Consolas", 11), bg=self.BG_CARD, fg=self.FG_TEXT,
                 insertbackground=self.FG_TEXT, relief=tk.FLAT).pack(side=tk.LEFT, padx=(5, 20))

        # 快捷按钮
        tk.Button(range_row, text="当前位置→Min",
                  command=lambda: self.range_min_var.set(self.pos_var.get()),
                  font=("Microsoft YaHei", 8), bg=self.BTN_BG, fg=self.FG_TEXT,
                  relief=tk.FLAT, padx=8).pack(side=tk.LEFT, padx=3)
        tk.Button(range_row, text="当前位置→Max",
                  command=lambda: self.range_max_var.set(self.pos_var.get()),
                  font=("Microsoft YaHei", 8), bg=self.BTN_BG, fg=self.FG_TEXT,
                  relief=tk.FLAT, padx=8).pack(side=tk.LEFT, padx=3)

        # 确认按钮
        tk.Button(
            range_frame, text="✓ 确认范围并保存",
            font=("Microsoft YaHei", 11, "bold"),
            bg="#2d5a2d", fg=self.FG_GREEN, activebackground="#3d7a3d",
            relief=tk.FLAT, padx=20, pady=6, cursor="hand2",
            command=self._confirm_range
        ).pack(pady=(5, 10))

    # ────── Tab: 两点标定 ──────

    def _build_calibrate_tab(self, parent):
        # 提示
        tk.Label(
            parent,
            text="  在「舵机范围检测」中确认范围后，在此进行两点标定\n"
                 "  程序将驱动舵机到两个位置，请测量并输入实际关节角度",
            font=("Microsoft YaHei", 9), fg=self.FG_DIM, bg=self.BG_DARK,
            justify=tk.LEFT, anchor="w"
        ).pack(fill=tk.X, padx=15, pady=10)

        # 标定点1
        p1_frame = tk.LabelFrame(
            parent, text="  标定点 1  ",
            font=("Microsoft YaHei", 10, "bold"),
            fg=self.FG_YELLOW, bg=self.BG_DARK, labelanchor="nw"
        )
        p1_frame.pack(fill=tk.X, padx=15, pady=5)

        p1_row = tk.Frame(p1_frame, bg=self.BG_DARK)
        p1_row.pack(fill=tk.X, padx=10, pady=8)

        tk.Label(p1_row, text="舵机位置:", font=("Microsoft YaHei", 10),
                 fg=self.FG_TEXT, bg=self.BG_DARK).pack(side=tk.LEFT)
        self.cal1_servo_var = tk.StringVar(value="")
        tk.Entry(p1_row, textvariable=self.cal1_servo_var, width=8,
                 font=("Consolas", 11), bg=self.BG_CARD, fg=self.FG_TEXT,
                 insertbackground=self.FG_TEXT, relief=tk.FLAT).pack(side=tk.LEFT, padx=5)

        tk.Button(p1_row, text="驱动到20%", command=lambda: self._drive_cal_point(0.2),
                  font=("Microsoft YaHei", 9), bg=self.BTN_BG, fg=self.FG_TEXT,
                  relief=tk.FLAT, padx=8).pack(side=tk.LEFT, padx=5)
        tk.Button(p1_row, text="驱动到0%", command=lambda: self._drive_cal_point(0.0),
                  font=("Microsoft YaHei", 9), bg=self.BTN_BG, fg=self.FG_TEXT,
                  relief=tk.FLAT, padx=8).pack(side=tk.LEFT, padx=5)

        p1_angle_row = tk.Frame(p1_frame, bg=self.BG_DARK)
        p1_angle_row.pack(fill=tk.X, padx=10, pady=(0, 8))

        tk.Label(p1_angle_row, text="测量角度:", font=("Microsoft YaHei", 10),
                 fg=self.FG_TEXT, bg=self.BG_DARK).pack(side=tk.LEFT)
        self.cal1_angle_var = tk.StringVar(value="0")
        tk.Entry(p1_angle_row, textvariable=self.cal1_angle_var, width=8,
                 font=("Consolas", 11), bg=self.BG_CARD, fg=self.FG_TEXT,
                 insertbackground=self.FG_TEXT, relief=tk.FLAT).pack(side=tk.LEFT, padx=5)
        tk.Label(p1_angle_row, text="°", font=("Microsoft YaHei", 10),
                 fg=self.FG_TEXT, bg=self.BG_DARK).pack(side=tk.LEFT)

        # 标定点2
        p2_frame = tk.LabelFrame(
            parent, text="  标定点 2  ",
            font=("Microsoft YaHei", 10, "bold"),
            fg=self.FG_YELLOW, bg=self.BG_DARK, labelanchor="nw"
        )
        p2_frame.pack(fill=tk.X, padx=15, pady=5)

        p2_row = tk.Frame(p2_frame, bg=self.BG_DARK)
        p2_row.pack(fill=tk.X, padx=10, pady=8)

        tk.Label(p2_row, text="舵机位置:", font=("Microsoft YaHei", 10),
                 fg=self.FG_TEXT, bg=self.BG_DARK).pack(side=tk.LEFT)
        self.cal2_servo_var = tk.StringVar(value="")
        tk.Entry(p2_row, textvariable=self.cal2_servo_var, width=8,
                 font=("Consolas", 11), bg=self.BG_CARD, fg=self.FG_TEXT,
                 insertbackground=self.FG_TEXT, relief=tk.FLAT).pack(side=tk.LEFT, padx=5)

        tk.Button(p2_row, text="驱动到80%", command=lambda: self._drive_cal_point(0.8),
                  font=("Microsoft YaHei", 9), bg=self.BTN_BG, fg=self.FG_TEXT,
                  relief=tk.FLAT, padx=8).pack(side=tk.LEFT, padx=5)
        tk.Button(p2_row, text="驱动到100%", command=lambda: self._drive_cal_point(1.0),
                  font=("Microsoft YaHei", 9), bg=self.BTN_BG, fg=self.FG_TEXT,
                  relief=tk.FLAT, padx=8).pack(side=tk.LEFT, padx=5)

        p2_angle_row = tk.Frame(p2_frame, bg=self.BG_DARK)
        p2_angle_row.pack(fill=tk.X, padx=10, pady=(0, 8))

        tk.Label(p2_angle_row, text="测量角度:", font=("Microsoft YaHei", 10),
                 fg=self.FG_TEXT, bg=self.BG_DARK).pack(side=tk.LEFT)
        self.cal2_angle_var = tk.StringVar(value="90")
        tk.Entry(p2_angle_row, textvariable=self.cal2_angle_var, width=8,
                 font=("Consolas", 11), bg=self.BG_CARD, fg=self.FG_TEXT,
                 insertbackground=self.FG_TEXT, relief=tk.FLAT).pack(side=tk.LEFT, padx=5)
        tk.Label(p2_angle_row, text="°", font=("Microsoft YaHei", 10),
                 fg=self.FG_TEXT, bg=self.BG_DARK).pack(side=tk.LEFT)

        # 计算按钮
        tk.Button(
            parent, text="📊 计算并保存校准结果",
            font=("Microsoft YaHei", 12, "bold"),
            bg="#2d4a6d", fg=self.FG_ACCENT, activebackground="#3d6a9d",
            relief=tk.FLAT, padx=25, pady=8, cursor="hand2",
            command=self._calculate_calibration
        ).pack(pady=15)

    # ────── Tab: 校准结果 ──────

    def _build_result_tab(self, parent):
        self.result_text = scrolledtext.ScrolledText(
            parent, bg=self.BG_CARD, fg=self.FG_TEXT,
            font=("Consolas", 10), relief=tk.FLAT, state=tk.DISABLED,
            insertbackground=self.FG_TEXT, wrap=tk.WORD
        )
        self.result_text.pack(fill=tk.BOTH, expand=True, padx=15, pady=15)

        # 验证区
        verify_frame = tk.Frame(parent, bg=self.BG_DARK)
        verify_frame.pack(fill=tk.X, padx=15, pady=(0, 15))

        tk.Label(verify_frame, text="测试角度:", font=("Microsoft YaHei", 10),
                 fg=self.FG_TEXT, bg=self.BG_DARK).pack(side=tk.LEFT)
        self.test_angle_var = tk.StringVar(value="45")
        tk.Entry(verify_frame, textvariable=self.test_angle_var, width=8,
                 font=("Consolas", 11), bg=self.BG_CARD, fg=self.FG_TEXT,
                 insertbackground=self.FG_TEXT, relief=tk.FLAT).pack(side=tk.LEFT, padx=5)
        tk.Label(verify_frame, text="°", font=("Microsoft YaHei", 10),
                 fg=self.FG_TEXT, bg=self.BG_DARK).pack(side=tk.LEFT)

        tk.Button(verify_frame, text="驱动测试", command=self._drive_test,
                  font=("Microsoft YaHei", 9), bg=self.BTN_BG, fg=self.FG_TEXT,
                  relief=tk.FLAT, padx=10).pack(side=tk.LEFT, padx=10)

    # ──────────────────── 关节选择 ────────────────────

    def _select_joint(self, finger, idx):
        """选择关节"""
        old = self._selected_joint
        self._selected_joint = (finger, idx)

        # 更新高亮
        if old and old in self.joint_buttons:
            self.joint_buttons[old].configure(bg=self.BG_CARD)
        self.joint_buttons[(finger, idx)].configure(bg=self.FG_ACCENT)

        # 获取关节配置
        jcfg = JOINT_CONFIG[finger][idx]
        name = jcfg.get("name", f"J{idx}")
        servo_id = jcfg["servo_id"]
        stype = jcfg["type"]

        self.info_label.configure(
            text=f"  {finger} / {name}  |  ID: {servo_id}  |  类型: {stype}"
        )

        # 加载已有数据
        self._load_joint_data(finger, idx)

        # 读取当前位置
        self._read_pos()

        self._log(f"选择关节: {finger}/{name} (ID:{servo_id})")

    def _load_joint_data(self, finger, idx):
        """加载已有校准数据到界面"""
        if finger in self.cal_data and idx < len(self.cal_data[finger]):
            entry = self.cal_data[finger][idx]
            if entry:
                self.range_min_var.set(str(entry.get("servo_min", "")))
                self.range_max_var.set(str(entry.get("servo_max", "")))
                self._log(f"  已有范围: [{entry.get('servo_min', '?')}, {entry.get('servo_max', '?')}]")
            else:
                self.range_min_var.set("")
                self.range_max_var.set("")
        else:
            self.range_min_var.set("")
            self.range_max_var.set("")

        # 更新结果显示
        self._update_result_display()

    # ──────────────────── 状态刷新 ────────────────────

    def _refresh_status(self):
        """刷新所有关节的校准状态"""
        for finger in FINGER_NAMES:
            if finger not in JOINT_CONFIG:
                continue
            for i in range(len(JOINT_CONFIG[finger])):
                key = (finger, i)
                has_cal = (finger in self.cal_data and
                           i < len(self.cal_data[finger]) and
                           self.cal_data[finger][i] and
                           "ratio" in self.cal_data[finger][i])
                if key in self.status_labels:
                    if has_cal:
                        self.status_labels[key].configure(text="✓", fg=self.FG_GREEN)
                    else:
                        self.status_labels[key].configure(text="○", fg=self.FG_DIM)

    # ──────────────────── 范围检测操作 ────────────────────

    def _on_slider_move(self, value):
        """滑块拖动回调"""
        if not self._selected_joint or not self.hand:
            return
        finger, idx = self._selected_joint
        jcfg = JOINT_CONFIG[finger][idx]
        pos = int(value)
        threading.Thread(
            target=self._move_thread, args=(jcfg, pos), daemon=True
        ).start()

    def _move_thread(self, jcfg, pos):
        speed = self.speed_var.get()
        ok = move_servo_raw(self.hand, jcfg, pos, speed=speed)
        actual = read_servo_raw(self.hand, jcfg)
        if actual is not None:
            self.root.after(0, lambda: self.pos_var.set(str(actual)))
            self.root.after(0, lambda: self.servo_slider.set(actual))

    def _adjust(self, delta):
        """微调舵机位置"""
        if not self._selected_joint or not self.hand:
            self._log("⚠ 请先选择关节并连接舵机", self.FG_RED)
            return
        finger, idx = self._selected_joint
        jcfg = JOINT_CONFIG[finger][idx]
        try:
            current = int(self.pos_var.get())
        except ValueError:
            current = 0
        target = current + delta
        threading.Thread(
            target=self._adjust_thread, args=(jcfg, target), daemon=True
        ).start()

    def _adjust_thread(self, jcfg, target):
        speed = self.speed_var.get()
        move_servo_raw(self.hand, jcfg, target, speed=speed)
        time.sleep(0.5)
        actual = read_servo_raw(self.hand, jcfg)
        if actual is not None:
            self.root.after(0, lambda: self.pos_var.set(str(actual)))
            self.root.after(0, lambda: self.servo_slider.set(actual))

    def _read_pos(self):
        """读取当前舵机位置"""
        if not self._selected_joint or not self.hand:
            return
        finger, idx = self._selected_joint
        jcfg = JOINT_CONFIG[finger][idx]
        threading.Thread(
            target=self._read_pos_thread, args=(jcfg,), daemon=True
        ).start()

    def _read_pos_thread(self, jcfg):
        pos = read_servo_raw(self.hand, jcfg)
        if pos is not None:
            self.root.after(0, lambda: self.pos_var.set(str(pos)))
            self.root.after(0, lambda: self.servo_slider.set(pos))
            self.root.after(0, lambda: self._log(f"  位置: {pos}"))
        else:
            self.root.after(0, lambda: self._log("  ✗ 读取失败", self.FG_RED))

    def _confirm_range(self):
        """确认舵机范围"""
        if not self._selected_joint:
            self._log("⚠ 请先选择关节", self.FG_RED)
            return

        try:
            smin = int(self.range_min_var.get())
            smax = int(self.range_max_var.get())
        except ValueError:
            self._log("⚠ 请输入有效的范围值", self.FG_RED)
            return

        if smin > smax:
            smin, smax = smax, smin
            self.range_min_var.set(str(smin))
            self.range_max_var.set(str(smax))

        if smax - smin < 50:
            self._log("⚠ 范围过小，请检查", self.FG_RED)
            return

        finger, idx = self._selected_joint
        jcfg = JOINT_CONFIG[finger][idx]

        # 保存到 cal_data
        if finger not in self.cal_data:
            self.cal_data[finger] = []
        while len(self.cal_data[finger]) <= idx:
            self.cal_data[finger].append({})

        entry = self.cal_data[finger][idx]
        entry["servo_id"] = jcfg["servo_id"]
        entry["name"] = jcfg.get("name", f"J{idx}")
        entry["type"] = jcfg["type"]
        entry["servo_min"] = smin
        entry["servo_max"] = smax

        self._save_json(self.cal_data, CALIBRATION_FILE)
        self._log(f"✓ 范围已保存: [{smin}, {smax}]", self.FG_GREEN)

        # 更新滑块范围提示
        self.servo_slider.configure(from_=smin, to=smax)

    # ──────────────────── 两点标定操作 ────────────────────

    def _get_servo_range(self):
        """获取当前选中关节的舵机范围"""
        if not self._selected_joint:
            return None, None
        finger, idx = self._selected_joint
        if finger in self.cal_data and idx < len(self.cal_data[finger]):
            entry = self.cal_data[finger][idx]
            if entry and "servo_min" in entry and "servo_max" in entry:
                return entry["servo_min"], entry["servo_max"]
        return None, None

    def _drive_cal_point(self, fraction):
        """驱动到标定点（范围的 fraction 处）"""
        if not self._selected_joint or not self.hand:
            self._log("⚠ 请先选择关节并连接", self.FG_RED)
            return

        smin, smax = self._get_servo_range()
        if smin is None:
            self._log("⚠ 请先在「舵机范围检测」中确认范围", self.FG_RED)
            return

        target = int(round(smin + (smax - smin) * fraction))
        finger, idx = self._selected_joint
        jcfg = JOINT_CONFIG[finger][idx]

        self._log(f"驱动到标定点 (范围 {fraction*100:.0f}%): 位置 {target}...")
        threading.Thread(
            target=self._drive_cal_thread, args=(jcfg, target), daemon=True
        ).start()

    def _drive_cal_thread(self, jcfg, target):
        move_servo_raw(self.hand, jcfg, target, speed=30)
        time.sleep(1.5)
        actual = read_servo_raw(self.hand, jcfg)
        if actual is None:
            actual = target
        self.root.after(0, lambda: self.pos_var.set(str(actual)))
        self.root.after(0, lambda: self.servo_slider.set(actual))

        # 更新标定点输入框
        finger, idx = self._selected_joint
        smin, smax = self._get_servo_range()
        span = smax - smin
        frac = (actual - smin) / span if span > 0 else 0
        if frac < 0.5:
            self.root.after(0, lambda: self.cal1_servo_var.set(str(actual)))
        else:
            self.root.after(0, lambda: self.cal2_servo_var.set(str(actual)))

        self.root.after(0, lambda: self._log(f"  已到达: {actual}"))

    def _calculate_calibration(self):
        """计算校准参数"""
        if not self._selected_joint:
            self._log("⚠ 请先选择关节", self.FG_RED)
            return

        try:
            pos1 = float(self.cal1_servo_var.get())
            pos2 = float(self.cal2_servo_var.get())
            angle1 = float(self.cal1_angle_var.get())
            angle2 = float(self.cal2_angle_var.get())
        except ValueError:
            self._log("⚠ 请填写完整的标定数据", self.FG_RED)
            return

        angle_diff = angle2 - angle1
        if abs(angle_diff) < 0.5:
            self._log("⚠ 两个角度太接近，无法计算", self.FG_RED)
            return

        ratio = (pos2 - pos1) / angle_diff
        offset = pos1 - ratio * angle1

        # 获取舵机范围
        smin, smax = self._get_servo_range()
        if smin is None:
            self._log("⚠ 请先确认舵机范围", self.FG_RED)
            return

        # 计算角度范围
        angle_at_min = (smin - offset) / ratio
        angle_at_max = (smax - offset) / ratio
        angle_min_cal = min(angle_at_min, angle_at_max)
        angle_max_cal = max(angle_at_min, angle_at_max)

        finger, idx = self._selected_joint
        jcfg = JOINT_CONFIG[finger][idx]

        # 保存
        if finger not in self.cal_data:
            self.cal_data[finger] = []
        while len(self.cal_data[finger]) <= idx:
            self.cal_data[finger].append({})

        self.cal_data[finger][idx] = {
            "servo_id": jcfg["servo_id"],
            "name": jcfg.get("name", f"J{idx}"),
            "type": jcfg["type"],
            "ratio": round(ratio, 4),
            "offset": round(offset, 2),
            "servo_min": smin,
            "servo_max": smax,
            "angle_min": round(angle_min_cal, 1),
            "angle_max": round(angle_max_cal, 1),
        }

        self._save_json(self.cal_data, CALIBRATION_FILE)

        self._log(f"✓ 校准完成! ratio={ratio:.4f}, offset={offset:.2f}", self.FG_GREEN)
        self._log(f"  角度范围: [{angle_min_cal:.1f}°, {angle_max_cal:.1f}°]")

        # 更新状态
        self._refresh_status()
        self._update_result_display()

        # 自动切换到结果tab
        self.notebook.select(2)

    # ──────────────────── 结果显示 ────────────────────

    def _update_result_display(self):
        """更新校准结果显示"""
        self.result_text.configure(state=tk.NORMAL)
        self.result_text.delete("1.0", tk.END)

        if not self._selected_joint:
            self.result_text.insert(tk.END, "  请选择关节\n")
            self.result_text.configure(state=tk.DISABLED)
            return

        finger, idx = self._selected_joint
        jcfg = JOINT_CONFIG[finger][idx]
        name = jcfg.get("name", f"J{idx}")

        self.result_text.insert(tk.END, f"  关节: {finger}/{name}  (ID:{jcfg['servo_id']})\n")
        self.result_text.insert(tk.END, f"  {'─' * 40}\n\n")

        if finger in self.cal_data and idx < len(self.cal_data[finger]):
            entry = self.cal_data[finger][idx]
            if entry:
                self.result_text.insert(tk.END, f"  servo_min  = {entry.get('servo_min', 'N/A')}\n")
                self.result_text.insert(tk.END, f"  servo_max  = {entry.get('servo_max', 'N/A')}\n\n")
                if "ratio" in entry:
                    self.result_text.insert(tk.END, f"  ratio      = {entry['ratio']}\n")
                    self.result_text.insert(tk.END, f"  offset     = {entry['offset']}\n\n")
                    self.result_text.insert(tk.END, f"  angle_min  = {entry.get('angle_min', 'N/A')}°\n")
                    self.result_text.insert(tk.END, f"  angle_max  = {entry.get('angle_max', 'N/A')}°\n\n")
                    self.result_text.insert(tk.END, f"  公式: servo = {entry['ratio']} × angle + {entry['offset']}\n")
                else:
                    self.result_text.insert(tk.END, "  尚未完成两点标定\n")
            else:
                self.result_text.insert(tk.END, "  暂无校准数据\n")
        else:
            self.result_text.insert(tk.END, "  暂无校准数据\n")

        self.result_text.configure(state=tk.DISABLED)

    # ──────────────────── 验证测试 ────────────────────

    def _drive_test(self):
        """驱动到测试角度"""
        if not self._selected_joint or not self.hand:
            self._log("⚠ 请先选择关节并连接", self.FG_RED)
            return

        finger, idx = self._selected_joint
        if finger not in self.cal_data or idx >= len(self.cal_data[finger]):
            self._log("⚠ 尚无校准数据", self.FG_RED)
            return

        entry = self.cal_data[finger][idx]
        if "ratio" not in entry:
            self._log("⚠ 尚未完成标定", self.FG_RED)
            return

        try:
            test_angle = float(self.test_angle_var.get())
        except ValueError:
            self._log("⚠ 请输入有效角度", self.FG_RED)
            return

        jcfg = JOINT_CONFIG[finger][idx]
        servo_pos = entry["ratio"] * test_angle + entry["offset"]
        servo_pos = int(round(servo_pos))

        # 约束范围
        smin = entry.get("servo_min", 0)
        smax = entry.get("servo_max", 4095)
        servo_pos = max(smin, min(smax, servo_pos))

        self._log(f"测试: {test_angle}° → 舵机 {servo_pos}")
        threading.Thread(
            target=self._test_thread, args=(jcfg, servo_pos), daemon=True
        ).start()

    def _test_thread(self, jcfg, pos):
        move_servo_raw(self.hand, jcfg, pos, speed=50)
        time.sleep(1.0)
        actual = read_servo_raw(self.hand, jcfg)
        self.root.after(0, lambda: self.pos_var.set(str(actual) if actual else "--"))
        if actual is not None:
            self.root.after(0, lambda: self.servo_slider.set(actual))
        self.root.after(0, lambda: self._log(f"  实际位置: {actual}"))

    # ──────────────────── 工具栏操作 ────────────────────

    def _ping_all(self):
        """Ping 所有舵机"""
        if not self.hand:
            self._log("⚠ 未连接", self.FG_RED)
            return
        self._log("正在 Ping 所有舵机...")
        threading.Thread(target=self._ping_thread, daemon=True).start()

    def _ping_thread(self):
        for finger in JOINT_CONFIG:
            for i, jcfg in enumerate(JOINT_CONFIG[finger]):
                handler = self.hand._get_handler(jcfg)
                model, comm_result, error = handler.ping(jcfg["servo_id"])
                if comm_result == 0 and error == 0:
                    self.root.after(0, lambda f=finger, j=jcfg:
                        self._log(f"  ✓ ID:{j['servo_id']:03d} 在线", self.FG_GREEN))
                else:
                    self.root.after(0, lambda f=finger, j=jcfg:
                        self._log(f"  ✗ ID:{j['servo_id']:03d} 无响应", self.FG_RED))

    def _save_cal(self):
        """保存校准数据"""
        self._save_json(self.cal_data, CALIBRATION_FILE)
        self._log(f"✓ 校准数据已保存到 {CALIBRATION_FILE}", self.FG_GREEN)

    def _load_cal(self):
        """加载校准数据"""
        self.cal_data = self._load_json(CALIBRATION_FILE)
        self._refresh_status()
        if self._selected_joint:
            finger, idx = self._selected_joint
            self._load_joint_data(finger, idx)
        self._log("✓ 校准数据已加载", self.FG_GREEN)

    # ──────────────────── 启动 ────────────────────

    def run(self):
        self.root.mainloop()

    def on_closing(self):
        if self.hand:
            try:
                self.hand.close()
            except Exception:
                pass
        self.root.destroy()


def main():
    root = tk.Tk()
    app = CalibrateApp(root)
    root.protocol("WM_DELETE_WINDOW", app.on_closing)
    app.run()


if __name__ == "__main__":
    main()