#!/usr/bin/env python3
# coding:UTF-8

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_srvs.srv import Trigger
import threading
import can
import os
import time
import struct

# 常量定义
CNT = 10000.0          # 电机编码器分辨率（脉冲/转）
SCREW_LEAD = 0.002     # 丝杆导程（米/转）
OFFSET = 0.12          # 机械零点偏移（米）
LEFT_CAN_ID = 0x01    # 左电机CAN ID
RIGHT_CAN_ID = 0x02   # 右电机CAN ID
CAN_LEFT_PORT = 'can8' # 左电机CAN接口
CAN_RIGHT_PORT = 'can9' # 右电机CAN接口

class LifterDriver(Node):
    def __init__(self):
        super().__init__('lifter_driver_node')
        
        # 初始化CAN接口
        self.setup_can_ports()   
        # 电机状态变量
        self.left_pos = OFFSET
        self.right_pos = OFFSET
        self.left_speed = 0.0
        self.right_speed = 0.0
        self.left_current = 0.0
        self.right_current = 0.0
        self.left_target = None
        self.right_target = None
        
        # 线程控制
        self.stop_event = threading.Event()
        self.left_thread = threading.Thread(target=self.left_motor_listener)
        self.right_thread = threading.Thread(target=self.right_motor_listener)
        # self.flush_timer = self.create_timer(10.0, self.flush_buffers)  # 每秒清理一次   
        # ROS接口
        self.setup_ros_interfaces()
        
        # 初始化电机参数
        self.init_motors()
        
        # 启动线程和定时器
        self.left_thread.start()
        self.right_thread.start()
        self.state_pub_timer = self.create_timer(0.1, self.publish_state)  # 
        self.control_timer = self.create_timer(0.1, self.send_position_commands)  # 
    # def flush_buffers(self):
    #     """定时清理发送和接收缓冲区"""
    #     self.left_bus.flush_tx_buffer()
    #     self.right_bus.flush_tx_buffer()
    def setup_can_ports(self):
        """配置CAN接口"""
        # 关闭可能已存在的接口
        os.system(f"sudo ip link set down {CAN_LEFT_PORT}")
        os.system(f"sudo ip link set down {CAN_RIGHT_PORT}")
        
        # 加载驱动并设置CAN参数
        os.system("sudo modprobe gs_usb")
        os.system(f"sudo ip link set {CAN_LEFT_PORT} type can bitrate 500000")
        os.system(f"sudo ip link set {CAN_RIGHT_PORT} type can bitrate 500000")
        os.system(f"sudo ip link set up {CAN_LEFT_PORT}")
        os.system(f"sudo ip link set up {CAN_RIGHT_PORT}")
        
        # 创建CAN总线对象
        try:
            self.left_bus = can.ThreadSafeBus(channel=CAN_LEFT_PORT, 
                                            interface='socketcan',
                                            bitrate=500000)
            self.right_bus = can.ThreadSafeBus(channel=CAN_RIGHT_PORT,
                                             interface='socketcan',
                                             bitrate=500000)
        except Exception as e:
            self.get_logger().error(f"CAN初始化失败: {e}")
            raise

    def setup_ros_interfaces(self):
        """设置ROS订阅、发布和服务"""
        # 控制指令订阅
        self.create_subscription(JointState, 
                               '/device/control/lifter_driver',
                               self.handle_control_command,
                               10)
        
        # 状态发布
        self.state_pub = self.create_publisher(JointState,
                                             '/device/state/lifter_driver',
                                             10)
        
        # 零点设置服务
        self.create_service(Trigger,
                          '/device/service/lifter/left/set_zero',
                          self.set_left_zero)
        self.create_service(Trigger,
                          '/device/service/lifter/right/set_zero',
                          self.set_right_zero)

    def init_motors(self):
        """初始化电机参数"""
        # 左电机初始化
        self.send_can_message(self.left_bus, LEFT_CAN_ID, [0x00, 0x1A, 0x4a, 0x00, 0x00, 0x00, 0x00, 0x00])  # 清除故障
        self.send_can_message(self.left_bus, LEFT_CAN_ID, [0x00, 0x1A, 0x02, 0x00, 0xd0, 0x09, 0x00, 0x00])  # 位置模式
        self.send_can_message(self.left_bus, LEFT_CAN_ID, [0x00, 0x1A, 0x1d, 0x04, 0x80, 0x00, 0x00, 0x01])  # 速度限制和使能
        self.send_can_message(self.left_bus, LEFT_CAN_ID, [0x00, 0x1A, 0x51, 0x00, 0x00, 0x4D, 0x00, 0x00])  # 绝对位置模式
        self.send_can_message(self.left_bus, LEFT_CAN_ID, [0x00, 0x1A, 0x0C, 0x00, 0x0A, 0x2E, 0x00, 0x00])  # 自动报告配置

        # 右电机初始化
        self.send_can_message(self.right_bus, RIGHT_CAN_ID, [0x00, 0x1A, 0x4a, 0x00, 0x00, 0x00, 0x00, 0x00])  # 清除故障
        self.send_can_message(self.right_bus, RIGHT_CAN_ID, [0x00, 0x1A, 0x02, 0x00, 0xd0, 0x09, 0x00, 0x00])  # 位置模式
        self.send_can_message(self.right_bus, RIGHT_CAN_ID, [0x00, 0x1A, 0x1d, 0x04, 0x80, 0x00, 0x00, 0x01])  # 速度限制和使能
        self.send_can_message(self.right_bus, RIGHT_CAN_ID, [0x00, 0x1A, 0x51, 0x00, 0x00, 0x4D, 0x00, 0x00])  # 绝对位置模式
        self.send_can_message(self.right_bus, RIGHT_CAN_ID, [0x00, 0x1A, 0x0C, 0x00, 0x0A, 0x2E, 0x00, 0x00])  # 自动报告配置

    def left_motor_listener(self):
        """左电机数据接收线程"""
        while not self.stop_event.is_set():
            try:
                msg = self.left_bus.recv(0.1)  # 100ms超时
                if msg is None:
                    continue
                    
                if msg.arbitration_id ==0x101:
                    self.process_motor_feedback(msg.data, is_left=True)
                    
            except Exception as e:
                self.get_logger().error(f"左电机接收错误: {e}")
                break

    def right_motor_listener(self):
        """右电机数据接收线程"""
        while not self.stop_event.is_set():
            try:
                msg = self.right_bus.recv(0.1)  # 100ms超时
                if msg is None:
                    continue
                    
                if msg.arbitration_id == 0x102:
                    self.process_motor_feedback(msg.data, is_left=False)
                    
            except Exception as e:
                self.get_logger().error(f"右电机接收错误: {e}")
                break

    def process_motor_feedback(self, data, is_left=True):
        """处理电机反馈数据"""
        if data[1] == 0x88:  # 自动报告帧
            if data[2] == 0xE8 and data[5] == 0xE9:  # 位置反馈
                pos_high = (data[3] << 8) | data[4]
                pos_low = (data[6] << 8) | data[7]
                position_raw = (pos_high << 16) | pos_low
                
                # 处理符号位
                if position_raw & 0x80000000:
                    position_raw -= 0x100000000
                
                # 转换为米
                position_m = position_raw / CNT * SCREW_LEAD + OFFSET
                
                if is_left:
                    self.left_pos = position_m
                else:
                    self.right_pos = position_m
                    
            elif data[2] == 0xE2 and data[5] == 0xE4:  # 电流反馈
                current_raw = (data[3] << 8) | data[4]
                rpm_raw = (data[6] << 8) | data[7]
                if rpm_raw & 0x8000:
                    rpm_raw -= 0x10000
                if current_raw & 0x8000:
                    current_raw -= 0x10000
                speed = rpm_raw / 60.0 * SCREW_LEAD * 4                
                current = current_raw / 1000.0  # 转换为A
                
                if is_left:
                    self.left_current = current
                    self.left_speed = speed
                else:
                    self.right_current = current
                    self.right_speed = speed
                    
        # self.get_logger().info(f"left_speed={self.left_speed}")
    def handle_control_command(self, msg):
        """处理控制指令"""
        if len(msg.position) >= 2:
            # 计算目标脉冲数
            self.left_target = int(CNT * (msg.position[0] - OFFSET) / SCREW_LEAD)
            self.right_target = int(CNT * (msg.position[1] - OFFSET) / SCREW_LEAD)

    def send_position_commands(self):
        """发送位置指令"""
        # 发送左电机位置
        if self.left_target is not None:
            try:
                self.send_position_command(self.left_bus, LEFT_CAN_ID, self.left_target)
            except can.CanError as e:
                self.control_timer.cancel()
                os.system(f"sudo ip link set down {CAN_LEFT_PORT}")
                os.system(f"sudo ip link set {CAN_LEFT_PORT} type can bitrate 500000")
                os.system(f"sudo ip link set up {CAN_LEFT_PORT}")
                self.send_can_message(self.left_bus, LEFT_CAN_ID, [0x00, 0x1A, 0x4a, 0x00, 0x00, 0x00, 0x00, 0x00])  # 清除故障
                self.send_can_message(self.left_bus, LEFT_CAN_ID, [0x00, 0x1A, 0x02, 0x00, 0xd0, 0x09, 0x00, 0x00])  # 位置模式
                self.send_can_message(self.left_bus, LEFT_CAN_ID, [0x00, 0x1A, 0x1d, 0x04, 0x80, 0x00, 0x00, 0x01])  # 速度限制和使能
                self.send_can_message(self.left_bus, LEFT_CAN_ID, [0x00, 0x1A, 0x51, 0x00, 0x00, 0x4D, 0x00, 0x00])  # 绝对位置模式
                self.send_can_message(self.left_bus, LEFT_CAN_ID, [0x00, 0x1A, 0x0C, 0x00, 0x0A, 0x2E, 0x00, 0x00])  # 自动报告配置
                self.control_timer.reset()
                return 
        #发送右电机位置
        if self.right_target is not None:
            try:
                self.send_position_command(self.right_bus, RIGHT_CAN_ID, self.right_target)
            except can.CanError as e:
                self.control_timer.cancel()
                os.system(f"sudo ip link set down {CAN_RIGHT_PORT}")
                os.system(f"sudo ip link set up {CAN_RIGHT_PORT}")
                os.system(f"sudo ip link set {CAN_RIGHT_PORT} type can bitrate 500000")
                self.send_can_message(self.right_bus, RIGHT_CAN_ID, [0x00, 0x1A, 0x4a, 0x00, 0x00, 0x00, 0x00, 0x00])  # 清除故障
                self.send_can_message(self.right_bus, RIGHT_CAN_ID, [0x00, 0x1A, 0x02, 0x00, 0xd0, 0x09, 0x00, 0x00])  # 位置模式
                self.send_can_message(self.right_bus, RIGHT_CAN_ID, [0x00, 0x1A, 0x1d, 0x04, 0x80, 0x00, 0x00, 0x01])  # 速度限制和使能
                self.send_can_message(self.right_bus, RIGHT_CAN_ID, [0x00, 0x1A, 0x51, 0x00, 0x00, 0x4D, 0x00, 0x00])  # 绝对位置模式
                self.send_can_message(self.right_bus, RIGHT_CAN_ID, [0x00, 0x1A, 0x0C, 0x00, 0x0A, 0x2E, 0x00, 0x00])  # 自动报告配置
                self.control_timer.reset()

    def send_position_command(self, bus, can_id, position):
        """发送单个电机位置指令"""

        # 分解32位位置为高低16位
        high_16 = (position >> 16) & 0xFFFF
        low_16 = position & 0xFFFF
            
        # 打包为大端字节
        high_bytes = struct.pack('>H', high_16)
        low_bytes = struct.pack('>H', low_16)
            
            # 构造CAN消息
        msg = can.Message(
                arbitration_id=can_id,
                data=[0x00, 0x1A, 0x50, high_bytes[0], high_bytes[1], 
                      0x05, low_bytes[0], low_bytes[1]],
                is_extended_id=False
            )   
        bus.flush_tx_buffer()               
        bus.send(msg,timeout=0.01)


    def set_left_zero(self, request, response):
        """设置左电机零点"""
        self.left_target = None
        self.send_can_message(self.left_bus, LEFT_CAN_ID, 
                            [0x00, 0x1A, 0x4c, 0x00, 0x00, 0x4d, 0x00, 0x00])
        response.success = True
        response.message = "左电机零点设置成功"
        return response

    def set_right_zero(self, request, response):
        """设置右电机零点"""
        self.right_target = None
        self.send_can_message(self.right_bus, RIGHT_CAN_ID, 
                            [0x00, 0x1A, 0x4c, 0x00, 0x00, 0x4d, 0x00, 0x00])
        response.success = True
        response.message = "右电机零点设置成功"
        return response

    def send_can_message(self, bus, can_id, data):
        """发送CAN消息通用方法"""
        try:
            msg = can.Message(
                arbitration_id=can_id,
                data=data,
                is_extended_id=False,       # 标准帧
                is_remote_frame=False       # 非远程帧
            )
            bus.send(msg,timeout=1.0)
            time.sleep(0.1)  # 防止消息拥堵
            print(bus.recv(1.0))
        except Exception as e:
            self.get_logger().error(f"发送CAN消息失败: {e}")

    def publish_state(self):
        """发布电机状态"""
        msg = JointState()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.position = [self.left_pos, self.right_pos]
        msg.velocity = [self.left_speed, self.right_speed]
        msg.effort = [self.left_current, self.right_current]
        self.state_pub.publish(msg)

    def cleanup(self):
        """清理资源"""
        self.stop_event.set()
        self.left_thread.join()
        self.right_thread.join()
        self.left_bus.shutdown()
        self.right_bus.shutdown()
        self.destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = LifterDriver()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cleanup()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
