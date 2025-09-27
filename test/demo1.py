#!/usr/bin/env python3
import rclpy
import math
import numpy as np
from bimax_msgs.msg import RobotCommand, MotorCommand, RobotState
from collections import deque

class ArmTester:
    def __init__(self):
        self.node = rclpy.create_node('arm_tester')
        
        # 初始化参数
        self.current_pos = np.zeros(8)
        self.last_pos = np.zeros(8)  # 新增：记录上一时刻位置
        self.target_pos = 0.0 # 目标位置 -45°
        self.actual_vel = np.zeros(8)  # 实际速度计算
        self.last_time = None  # 用于速度计算的时间戳
        
        # 数据记录
        self.time_history = deque(maxlen=1000)
        self.pos_history = deque(maxlen=1000)
        self.vel_history = deque(maxlen=1000)  # 新增：速度记录
        
        # ROS接口
        self.sub = self.node.create_subscription(
            RobotState, '/bimaxArmStateValues', self.state_callback, 10)
        self.pub = self.node.create_publisher(
            RobotCommand, '/bimaxArmCommandValues', 10)
        
        # 立即发送目标位置
        self.send_target_position()
        
        # 启动监控定时器
        self.monitor_timer = self.node.create_timer(0.1, self.monitor_performance)

    def state_callback(self, msg):
        """更新关节状态并计算速度"""
        current_time = self.node.get_clock().now().nanoseconds / 1e9
        
        for i in range(7):
            if not np.isnan(msg.motor_state[i].q):
                self.last_pos[i] = self.current_pos[i]  # 保存上一时刻位置
                self.current_pos[i] = msg.motor_state[i].q
                
                # 计算速度（数值微分法）
                if self.last_time is not None:
                    dt = current_time - self.last_time
                    if dt > 1e-6:  # 避免除以0
                        self.actual_vel[i] = (self.current_pos[i] - self.last_pos[i]) / dt
        
        self.last_time = current_time

    def send_target_position(self):
        """发送目标位置指令"""
        cmd = RobotCommand()
        for i in range(8):
            motor_cmd = MotorCommand()
            motor_cmd.id = i
            if i == 6:  # 控制关节1
                motor_cmd.q = self.target_pos
            cmd.motor_command.append(motor_cmd)
        self.pub.publish(cmd)
        print(f"\n已发送目标位置: {math.degrees(self.target_pos):.1f}°")

    def monitor_performance(self):
        """监控运动性能（含速度）"""
        if self.last_time is None:
            return
            
        current_time = self.node.get_clock().now().nanoseconds / 1e9
        elapsed = current_time - self.last_time
        
        # 记录数据
        self.time_history.append(current_time)
        self.pos_history.append(self.current_pos[1])
        self.vel_history.append(self.actual_vel[1])  # 记录关节1的速度
        
        # 计算性能指标
        error = math.degrees(abs(self.current_pos[1] - self.target_pos))
        current_vel_deg = math.degrees(abs(self.actual_vel[1]))
        
        # 实时显示
        print(f"位置误差: {error:.2f}° | 当前速度: {current_vel_deg:.2f}rad/s", end='\r')
        
        # 稳定判断（位置误差<1°且速度<1°/s）
        if error < 1.0 and current_vel_deg < 1.0:
            print(f"\n运动完成! 最终误差: {error:.2f}° 最终速度: {current_vel_deg:.2f}rad/s")
            self.monitor_timer.cancel()

def main(args=None):
    rclpy.init(args=args)
    tester = ArmTester()
    try:
        rclpy.spin(tester.node)
    except KeyboardInterrupt:
        # 打印最终速度统计
        if len(tester.vel_history) > 0:
            max_vel = math.degrees(max(np.abs(tester.vel_history)))
            avg_vel = math.degrees(np.mean(np.abs(tester.vel_history)))
            print(f"\n最大速度: {max_vel:.2f}°/s")
            print(f"平均速度: {avg_vel:.2f}°/s")
    finally:
        tester.node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()