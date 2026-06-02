#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""
单个 STS 舵机控制类（基于 scservo_sdk）
支持 ping、移动到位并等待停止、关闭端口。
"""

import sys
import os
import time

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from scservo_sdk import *
from scservo_sdk.sms_sts import sms_sts


class STSServo:
    """STS/SMS 系列舵机控制类"""

    def __init__(self, port='COM8', baudrate=1000000, servo_id=1):
        """
        初始化舵机连接
        :param port: 串口号，如 'COM8' 或 '/dev/ttyUSB0'
        :param baudrate: 波特率，默认 1000000
        :param servo_id: 舵机 ID，默认 1
        """
        self.port = port
        self.baudrate = baudrate
        self.servo_id = servo_id

        self.port_handler = None
        self.packet_handler = None
        self._is_open = False

    def open(self):
        """打开端口并设置波特率"""
        self.port_handler = PortHandler(self.port)
        if not self.port_handler.openPort():
            raise IOError(f"无法打开端口: {self.port}")
        if not self.port_handler.setBaudRate(self.baudrate):
            self.port_handler.closePort()
            raise IOError(f"波特率设置失败: {self.baudrate}")

        self.packet_handler = sms_sts(self.port_handler)
        self._is_open = True
        print(f"端口 {self.port} 打开成功，波特率 {self.baudrate}")

    def ping(self):
        """检测舵机是否在线，返回型号；失败则抛出异常"""
        if not self._is_open:
            raise RuntimeError("端口未打开，请先调用 open()")

        model_number, comm_result, error = self.packet_handler.ping(self.servo_id)
        if comm_result != COMM_SUCCESS:
            raise ConnectionError(f"Ping 失败: {self.packet_handler.getTxRxResult(comm_result)}")
        if error != 0:
            raise ConnectionError(f"Ping 错误: {self.packet_handler.getRxPacketError(error)}")

        print(f"[ID:{self.servo_id:03d}] Ping 成功，型号: {model_number}")
        return model_number

    def move_to(self, position, speed=60, acceleration=50, wait=True):
        """
        控制舵机转到指定位置
        :param position: 目标位置（0~4095）
        :param speed: 速度（0~？，默认 60）
        :param acceleration: 加速度（默认 50）
        :param wait: 是否等待运动完成，默认 True
        """
        if not self._is_open:
            raise RuntimeError("端口未打开，请先调用 open()")

        print(f"舵机 {self.servo_id} 移动到 {position} ...")
        comm_result, error = self.packet_handler.WritePosEx(
            self.servo_id, position, speed, acceleration
        )
        if comm_result != COMM_SUCCESS:
            raise IOError(f"发送失败: {self.packet_handler.getTxRxResult(comm_result)}")
        if error != 0:
            raise IOError(f"命令错误: {self.packet_handler.getRxPacketError(error)}")

        if wait:
            self._wait_until_stop()
            print(f"已到达 {position}")

    def _wait_until_stop(self):
        """内部方法：循环查询直到舵机停止"""
        while True:
            moving, comm_result, error = self.packet_handler.ReadMoving(self.servo_id)
            if comm_result != COMM_SUCCESS:
                raise IOError(f"读取状态失败: {self.packet_handler.getTxRxResult(comm_result)}")
            if error != 0:
                raise IOError(f"错误码: {self.packet_handler.getRxPacketError(error)}")
            if moving == 0:   # 0 表示已停止
                break
            time.sleep(0.05)

    def close(self):
        """关闭端口，释放资源"""
        if self.port_handler and self._is_open:
            self.port_handler.closePort()
            self._is_open = False
            print("端口已关闭")

    def __enter__(self):
        """上下文管理器入口，自动打开端口"""
        self.open()
        return self

    def __exit__(self, exc_type, exc_val, exc_tb):
        """上下文管理器出口，自动关闭端口"""
        self.close()


# ========== 使用示例 ==========
if __name__ == "__main__":
    # 方法1：普通调用
    servo = STSServo(port='COM8', baudrate=1000000, servo_id=17)
    try:
        servo.open()
        servo.ping()
        servo.move_to(2000, speed=900, acceleration=50)   # 默认 wait=True
        time.sleep(3)
        servo.move_to(0, speed=900, acceleration=50)
    finally:
        servo.close()

    # 方法2：使用 with 语句（自动打开/关闭）
    # with STSServo(port='COM8', baudrate=1000000, servo_id=17) as servo:
    #     servo.ping()
    #     servo.move_to(2000)
    #     time.sleep(0.5)
    #     servo.move_to(0)