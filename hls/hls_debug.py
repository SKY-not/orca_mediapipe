#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import os
import time

# ------------------------------------------------------------
# 1. 强制优先使用本地 SDK（插入到搜索路径最前面）
# ------------------------------------------------------------
PROJECT_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
if PROJECT_ROOT not in sys.path:
    sys.path.insert(0, PROJECT_ROOT)

# ------------------------------------------------------------
# 2. 导入 SDK 模块（直接从本地 scservo_sdk 导入）
# ------------------------------------------------------------
from scservo_sdk import *                    # 基础类与常量
from scservo_sdk.hls import hls     # 显式导入 HLS 协议类

# ------------------------------------------------------------
# 3. 配置参数
# ------------------------------------------------------------
PORT_NAME = 'COM8'           # 请改为你的实际端口号
BAUDRATE = 1000000
SERVO_ID = 1

# ------------------------------------------------------------
# 4. 初始化端口和协议处理器
# ------------------------------------------------------------
portHandler = PortHandler(PORT_NAME)
packetHandler = hls(portHandler)


# ------------------------------------------------------------
# 5. 打开串口并设置波特率
# ------------------------------------------------------------
def open_port():
    print(f"[INFO] 正在打开串口 {PORT_NAME} ...")
    if portHandler.openPort():
        print("[OK] 串口打开成功")
    else:
        print("[ERROR] 串口打开失败，请检查端口号及权限")
        sys.exit(1)

    print(f"[INFO] 正在设置波特率为 {BAUDRATE} ...")
    if portHandler.setBaudRate(BAUDRATE):
        print("[OK] 波特率设置成功")
    else:
        print("[ERROR] 波特率设置失败")
        portHandler.closePort()
        sys.exit(1)

# ------------------------------------------------------------
# 6. 舵机功能测试函数
# ------------------------------------------------------------
def ping_servo(servo_id):
    """检测舵机是否在线"""
    model_number, comm_result, error = packetHandler.ping(servo_id)
    if comm_result != COMM_SUCCESS:
        print(f"[Ping] 通信失败: {packetHandler.getTxRxResult(comm_result)}")
        return False
    if error != 0:
        print(f"[Ping] 舵机返回错误: {packetHandler.getRxPacketError(error)}")
        return False
    print(f"[Ping] 舵机 ID:{servo_id} 在线, 型号: {model_number}")
    return True

def read_servo_status(servo_id):
    """读取舵机当前位置、速度、电压、温度"""
    # 读取位置和速度
    pos, speed, comm_result, error = packetHandler.ReadPosSpeed(servo_id)
    if comm_result != COMM_SUCCESS:
        print(f"[读取] 位置/速度读取失败: {packetHandler.getTxRxResult(comm_result)}")
        return
    if error != 0:
        print(f"[读取] 舵机错误: {packetHandler.getRxPacketError(error)}")
        return

    # 读取电压 (单位: 毫伏)
    voltage, comm_result, error = packetHandler.ReadVoltage(servo_id)
    if comm_result != COMM_SUCCESS:
        voltage = -1

    # 读取温度 (单位: 摄氏度)
    temp, comm_result, error = packetHandler.ReadTemperature(servo_id)
    if comm_result != COMM_SUCCESS:
        temp = -1

    print(f"[状态] ID:{servo_id} | 位置: {pos} | 速度: {speed} | 电压: {voltage/1000:.2f}V | 温度: {temp}°C")

def move_servo(servo_id, position, speed=500, acceleration=50, torque=500):
    """
    控制舵机运动 (同步写位置)
    position: 目标位置 (0~4095)
    speed: 速度 (0~1023, 数值越大越快)
    acceleration: 加速度 (0~254)
    torque: 扭矩限制 (0~1023)
    """
    print(f"[控制] 正在发送指令: ID:{servo_id} -> 位置 {position}")
    comm_result, error = packetHandler.WritePosEx(servo_id, position, speed, acceleration, torque)
    if comm_result != COMM_SUCCESS:
        print(f"[控制] 指令发送失败: {packetHandler.getTxRxResult(comm_result)}")
        return False
    if error != 0:
        print(f"[控制] 舵机返回错误: {packetHandler.getRxPacketError(error)}")
        return False
    print("[控制] 指令发送成功")
    return True

def wait_for_motion_done(servo_id):
    """等待舵机运动完成"""
    while True:
        moving, comm_result, error = packetHandler.ReadMoving(servo_id)
        if comm_result == COMM_SUCCESS and moving == 0:
            break
        time.sleep(0.05)
    print("[控制] 运动完成")

def interactive_test():
    """交互式调试菜单"""
    print("\n" + "="*50)
    print("飞特 HLS 舵机调试工具")
    print("="*50)
    if not ping_servo(SERVO_ID):
        print("[ERROR] 无法连接到舵机，请检查接线、供电及 ID")
        return

    while True:
        print("\n请选择操作:")
        print("1. 读取舵机状态")
        print("2. 位置控制测试 (来回摆动)")
        print("3. 自定义位置控制")
        print("4. 读取电压/温度")
        print("5. 重新 Ping 检测")
        print("q. 退出")
        choice = input("请输入选项: ").strip()

        if choice == '1':
            read_servo_status(SERVO_ID)

        elif choice == '2':
            print("[测试] 舵机将先转到 4095 再回到 0，请确保舵机运动范围内无障碍物！")
            input("按回车键开始...")
            move_servo(SERVO_ID, 4095, speed=800, acceleration=50)
            wait_for_motion_done(SERVO_ID)
            read_servo_status(SERVO_ID)

            time.sleep(0.5)
            move_servo(SERVO_ID, 0, speed=800, acceleration=50)
            wait_for_motion_done(SERVO_ID)
            read_servo_status(SERVO_ID)

        elif choice == '3':
            try:
                pos_input = int(input("请输入目标位置 (0~4095): "))
                if 0 <= pos_input <= 4095:
                    move_servo(SERVO_ID, pos_input)
                    wait_for_motion_done(SERVO_ID)
                    read_servo_status(SERVO_ID)
                else:
                    print("[错误] 位置超出范围")
            except ValueError:
                print("[错误] 请输入数字")

        elif choice == '4':
            voltage, _, _ = packetHandler.ReadVoltage(SERVO_ID)
            temp, _, _ = packetHandler.ReadTemperature(SERVO_ID)
            print(f"[电压] {voltage/1000:.2f}V | [温度] {temp}°C")

        elif choice == '5':
            ping_servo(SERVO_ID)

        elif choice.lower() == 'q':
            break
        else:
            print("[错误] 无效选项")

# ------------------------------------------------------------
# 7. 主程序入口
# ------------------------------------------------------------
if __name__ == "__main__":
    open_port()
    try:
        interactive_test()
    except KeyboardInterrupt:
        print("\n[INFO] 用户中断")
    finally:
        print("[INFO] 正在关闭串口...")
        portHandler.closePort()
        print("[INFO] 程序结束")