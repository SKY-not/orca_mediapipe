#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import os
import time

PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

from scservo_sdk import *
from scservo_sdk.hls import hls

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

        # 电压和温度可能无专用函数，这里先设为 -1，你可以用后续提供的寄存器读取方法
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


# ------------------------------------------------------------
# 演示双舵机控制
# ------------------------------------------------------------
def demo():
    # 创建16个舵机实例，共用串口 COM8
    SERVO_COUNT = 16
    servos = []  # 数组存储所有舵机实例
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

        # 依次将每个舵机转到 2000，并等待完成
        target = 2000
        speed = 300
        for i, servo in enumerate(servos, start=1):
            print(f"舵机 {i} 转到 {target}")
            servo.move_to(target, speed=speed, wait=False)  # wait=True 等待该舵机到位
            time.sleep(0.2)  # 可适当延时，避免电流冲击

        print("\n所有舵机已到位，开始依次回零...")
        time.sleep(3)
        # 依次将每个舵机转回 0
        zero_position = False
        for i, servo in enumerate(servos, start=1):
            print(f"舵机 {i} 回零")
            servo.move_to(zero_position, speed=speed, wait=False)
            time.sleep(0.2)

        print("\n=== 演示结束 ===")

    finally:
        # 安全关闭所有舵机（假设类方法支持）
        HLS_Servo.close_all()
        # 或者逐个关闭
        # for servo in servos:
        #     servo.close()  # 如果有单独关闭方法


if __name__ == "__main__":
    demo()