#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
单个 STS 舵机控制类（基于 scservo_sdk.sms_sts）
与 HLS 系列舵机控制类（基于 scservo_sdk.hls）
合并版，支持 ping、移动到位并等待停止、关闭端口。
"""

import sys
import os
import time

# 添加项目根目录到 sys.path，确保可以导入 scservo_sdk
PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from scservo_sdk import *                     # 公共定义（COMM_SUCCESS等）
from scservo_sdk.sms_sts import sms_sts      # STS/SMS 系列
from scservo_sdk.hls import hls              # HLS 系列


# ============================================
# 1. STS/SMS 系列舵机控制类
# ============================================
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
        :param speed: 速度（默认 60）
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


# ============================================
# 2. HLS 系列舵机控制类（支持多舵机共享端口）
# ============================================
class HLS_Servo:
    # 类变量：共享端口和协议处理器
    _portHandler = None
    _packetHandler = None
    _port_name = None
    _baudrate = None

    def __init__(self, servo_id, port='COM8', baudrate=1000000):
        """
        初始化舵机实例（可创建多个，共享串口）
        :param servo_id: 舵机 ID
        :param port: 串口号
        :param baudrate: 波特率
        """
        self.servo_id = servo_id

        # 如果端口尚未打开，则初始化
        if HLS_Servo._portHandler is None:
            HLS_Servo._port_name = port
            HLS_Servo._baudrate = baudrate
            HLS_Servo._portHandler = PortHandler(port)
            HLS_Servo._packetHandler = hls(HLS_Servo._portHandler)

            if not HLS_Servo._portHandler.openPort():
                raise Exception(f"无法打开串口 {port}")
            if not HLS_Servo._portHandler.setBaudRate(baudrate):
                HLS_Servo._portHandler.closePort()
                raise Exception(f"波特率 {baudrate} 设置失败")
            print(f"[INFO] 串口 {port} 已打开，波特率 {baudrate}")

        self.portHandler = HLS_Servo._portHandler
        self.packetHandler = HLS_Servo._packetHandler
        print(f"[INFO] 舵机实例 ID:{servo_id} 已创建")

    def ping(self):
        model, comm_result, error = self.packetHandler.ping(self.servo_id)
        if comm_result != COMM_SUCCESS:
            print(f"[Ping ID:{self.servo_id}] 通信失败: {self.packetHandler.getTxRxResult(comm_result)}")
            return False
        if error != 0:
            print(f"[Ping ID:{self.servo_id}] 舵机错误: {self.packetHandler.getRxPacketError(error)}")
            return False
        print(f"[Ping ID:{self.servo_id}] 在线，型号: {model}")
        return True

    def read_status(self):
        pos, speed, comm_result, error = self.packetHandler.ReadPosSpeed(self.servo_id)
        if comm_result != COMM_SUCCESS:
            print(f"[读取 ID:{self.servo_id}] 失败: {self.packetHandler.getTxRxResult(comm_result)}")
            return None

        # 电压和温度可能无专用函数，这里先设为 -1，后续可通过寄存器读取
        voltage = -1
        temp = -1

        status = {
            'position': pos,
            'speed': speed,
            'voltage': voltage,
            'temperature': temp
        }
        print(f"[状态 ID:{self.servo_id}] 位置:{pos} 速度:{speed}")
        return status

    def move_to(self, position, speed=800, acceleration=50, torque=500, wait=True):
        if not (0 <= position <= 4095):
            raise ValueError("位置值必须在 0~4095 之间")

        print(f"[控制 ID:{self.servo_id}] 移动到 {position}")
        comm_result, error = self.packetHandler.WritePosEx(
            self.servo_id, position, speed, acceleration, torque
        )
        if comm_result != COMM_SUCCESS:
            print(f"[控制 ID:{self.servo_id}] 发送失败: {self.packetHandler.getTxRxResult(comm_result)}")
            return False
        if error != 0:
            print(f"[控制 ID:{self.servo_id}] 舵机错误: {self.packetHandler.getRxPacketError(error)}")
            return False

        if wait:
            self.wait_for_stop()
        return True

    def wait_for_stop(self):
        while True:
            moving, comm_result, error = self.packetHandler.ReadMoving(self.servo_id)
            if comm_result == COMM_SUCCESS and moving == 0:
                break
            time.sleep(0.05)
        print(f"[控制 ID:{self.servo_id}] 运动完成")

    @classmethod
    def close_all(cls):
        """关闭共享串口"""
        if cls._portHandler is not None:
            cls._portHandler.closePort()
            cls._portHandler = None
            cls._packetHandler = None
            print("[INFO] 串口已关闭")


# ============================================
# 3. 联合演示（按需取消注释）
# ============================================
def demo():
    # --- 演示 1: 控制单个 STS 舵机 ---
    '''print("\n===== 演示 STS 舵机 =====")
    sts = STSServo(port='COM8', baudrate=1000000, servo_id=17)
    try:
        sts.open()
        sts.ping()
        sts.move_to(2000, speed=900, acceleration=50)   # wait=True
        time.sleep(5)
        sts.move_to(0, speed=900, acceleration=50)
    finally:
        sts.close()'''

    # --- 演示 2: 控制多个 HLS 舵机（16个） ---
    print("\n===== 演示 HLS 舵机（16路） =====")
    SERVO_COUNT = 16
    servos = []
    for i in range(1, SERVO_COUNT + 1):
        servo = HLS_Servo(servo_id=i, port='COM8')
        servos.append(servo)

    try:
        # 逐一检查舵机是否在线
        for i, servo in enumerate(servos, start=1):
            if not servo.ping():
                print(f"舵机 {i} 未响应，请检查接线、供电")
            else:
                print(f"舵机 {i} 响应正常")

        print("\n=== 16路舵机依次转动演示 ===")
        target = 2000
        speed = 300
        for i, servo in enumerate(servos, start=1):
            print(f"舵机 {i} 转到 {target}")
            servo.move_to(target, speed=speed, wait=False)
            time.sleep(0.5)

        print("\n所有舵机已到位，开始依次回零...")
        time.sleep(3)
        zero_position = 0
        for i, servo in enumerate(servos, start=1):
            print(f"舵机 {i} 回零")
            servo.move_to(zero_position, speed=speed, wait=False)
            time.sleep(0.5)

        print("\n=== 演示结束 ===")

    finally:
        HLS_Servo.close_all()


if __name__ == "__main__":
    demo()