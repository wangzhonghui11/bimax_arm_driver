#!/usr/bin/env python3
# coding:UTF-8

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
import signal
import threading
import can
import os
import time
import struct

# from hrobot_motor_driver.srv import LeftHandCommand, LeftHandCommandResponse
from bimax_msgs.msg import RobotState, MotorState, RobotCommand, MotorCommand

offset = 0.12
CNT = 10000.0
# CNT = 40000.0
SCREW_LEAD = 2

class LifterDriver(Node):
    def __init__(self):
        super().__init__('lifter_driver_node1')
        self.recieveThread = threading.Thread(target=self.data_recieve)
        self.stopEvent = threading.Event()
        self.leftPos = 0.0
        self.rightPos = 0.0
        self.leftSpeed = 0.0
        self.rightSpeed = 0.0
        self.leftCurrent = 0.0
        self.rightCurrent = 0.0
        self.lastLeftTarget = None

        os.system("sudo ip link set down can9")
        os.system("sudo modprobe gs_usb")
        os.system("sudo ip link set can9 type can bitrate 500000")
        os.system("sudo ip link set up can9")

        self.bus = can.interface.Bus(channel='can9', interface='socketcan', bitrate=500000)
        # 清除故障码
        self.send_msg([0x00, 0x1A, 0x4a, 0x00, 0x00, 0x00, 0x00, 0x00])
        # 发送设置当前模式为位置PC控制，设置位置加减速时间
        # self.send_msg([0x00, 0x1A, 0x02, 0x00, 0xd0, 0x09, 0x01, 0x03])
        self.send_msg([0x00, 0x1A, 0x02, 0x00, 0xd0, 0x09, 0x00, 0x00])
        # 发送设置最高速度，设置使能电机锁轴
        # self.send_msg([0x00, 0x1A, 0x1d, 0x00, 0xa0, 0x00, 0x00, 0x01])
        self.send_msg([0x00, 0x1A, 0x1d, 0x04, 0x80, 0x00, 0x00, 0x01])
        # # 设置为相对位置控制,回零指令
        # self.send_msg([0x00, 0x1A, 0x51, 0x00, 0x01, 0x53, 0x00, 0x00])
        # 设置为绝对位置控制,停止运动
        self.send_msg([0x00, 0x1A, 0x51, 0x00, 0x00, 0x4D, 0x00, 0x00])
        # 设置自动报告（0x0A 10ms频率，只上报位置）
        self.send_msg([0x00, 0x1A, 0x0C, 0x00, 0x0A, 0x2E, 0x00, 0x00])

        self.create_subscription(JointState, '/device/control/lifter_driver', self.handle_control, 10)
        self.pub = self.create_publisher(JointState,'/device/state/lifter_driver',10)
        self.create_service(Trigger, '/device/service/lifter/left/set_zero', self.set_left_zero)

        self.recieveThread.start()
        self.statePubTimer = self.create_timer(1.0 / 100, self.publish_state)
        self.controlTimer = self.create_timer(1.0 / 100, self.send_pos)

    def data_recieve(self):
        while not self.stopEvent.is_set():
            try:
                msg = self.bus.recv(1)
            except Exception as e:
                self.get_logger().warn(f"{e}")
                break
            if msg is None:
                continue
            # for i in range(len(msg.data)):
            #     print(msg.data[i])
            # # 判断是否是自动上报帧（0x100 + ID）
            if msg.arbitration_id == 0x102:  # 假设设备ID是0x01
                if len(msg.data) >= 8 and msg.data[1] == 0x88:
                    if msg.data[2] == 0xE8 and msg.data[5] == 0xE9:  # 位置反馈
                        pos_high = (msg.data[3] << 8) | msg.data[4]
                        pos_low = (msg.data[6] << 8) | msg.data[7]
                        position_raw  = (pos_high << 16) | pos_low
                        if position_raw & 0x80000000:
                           position_raw -= 0x100000000
                        self.leftPos = position_raw / CNT * SCREW_LEAD / 1000.0 + offset
                    else:
                        if msg.data[2] == 0xE2:  # 电流反馈
                            current_raw = (msg.data[3] << 8) | msg.data[4]
                            if current_raw & 0x8000:
                                current_raw -= 0x10000
                            self.leftCurrent = current_raw / 1000.0
                        if msg.data[5] == 0xE4:  # 速度反馈
                            rpm_raw = (msg.data[6] << 8) | msg.data[7]
                            if rpm_raw & 0x8000:
                                rpm_raw -= 0x10000
                            # 这里的速度是每分钟的圈数，对应一圈是2mm，最终要转化为m/s，实测速度要乘以4
                            self.leftSpeed = rpm_raw / 60.0 * SCREW_LEAD / 1000.0 * 4

    def handle_control(self, msg):
        # 10000是电机脉冲当量，对应1圈的脉冲数，2是丝杆导程（mm）
        # self.send_pos(int(10000 * (msg.position[0] - offset) * 1000 / 2))
        self.lastLeftTarget = int(CNT * (msg.position[0] - offset) * 1000 / SCREW_LEAD)

    def set_left_zero(self, request, response):
        self.lastLeftTarget = None
        # 设置回零指令，同时停止
        self.send_msg([0x00, 0x1A, 0x4b, 0x00, 0x00, 0x4d, 0x00, 0x00])
        response.success = True
        response.message = "Set successfully"
        return response

    def publish_state(self):
        msg = JointState()
        msg.position = [self.leftPos, self.rightPos]
        msg.velocity = [self.leftSpeed, self.rightSpeed]
        msg.effort = [self.leftCurrent, self.rightCurrent]
        self.pub.publish(msg)

    def send_msg(self, data):
        msg = can.Message(
            arbitration_id=0x02,        # CAN ID（十六进制）
            data=data,                  # 数据（最多8字节）
            is_extended_id=False,       # 标准帧
            is_remote_frame=False       # 非远程帧
        )
        self.bus.send(msg)
        time.sleep(0.1)
        print(self.bus.recv(1.0))

    def send_msg_no_sleep(self, data):
        msg = can.Message(
            arbitration_id=0x02,        # CAN ID（十六进制）
            data=data,                  # 数据（最多8字节）
            is_extended_id=False,       # 标准帧
            is_remote_frame=False       # 非远程帧
        )
        self.bus.send(msg)

    def send_pos(self):
        if self.lastLeftTarget == None:
            return
        pos_data = self.lastLeftTarget
        high_16_bits = (pos_data >> 16) & 0xFFFF
        low_16_bits = pos_data & 0xFFFF
        # 将高 16 位数据打包为大端序的 2 字节（无符号短整型）
        high_16_bytes = struct.pack('>H', high_16_bits)

        # 将低 16 位数据打包为大端序的 2 字节（无符号短整型）
        low_16_bytes = struct.pack('>H', low_16_bits)
        try:
            self.send_msg_no_sleep([0x00, 0x1A, 0x50, high_16_bytes[0], high_16_bytes[1],
                                0x05, low_16_bytes[0], low_16_bytes[1]])
        except can.CanError as e:
            self.get_logger().error(f"CAN error: {e}")
            return
        
    def read_pos(self):
        self.leftPos = 0.0
        self.rightPos = 0.0

    def cleaup(self):
        self.lastLeftTarget = None
        self.statePubTimer.shutdown()
        self.controlTimer.shutdown()
        self.stopEvent.set()
        self.bus.shutdown()
        self.recieveThread.join()
        self.destroy_node()

if __name__ == "__main__":
    rclpy.init()
    node = LifterDriver()
    # statePubRate = node.create_rate(100)
    try:
        rclpy.spin(node)
        # while rclpy.ok():
        #     node.publish_state()
        #     statePubRate.sleep()
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()