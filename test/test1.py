#!/usr/bin/env python3
import rclpy
import numpy as np
from bimax_msgs.msg import RobotCommand, MotorCommand, RobotState
import time
class ArmTester:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('arm_tester')
        
        # 运动参数
        self.max_pos = 0.3    # 最大位置 (0.2弧度)
        self.min_pos = -0.3   # 最小位置 (-0.2弧度)
        self.speed = 0.5     # 运动速度 (弧度/秒)
        
        # 运动状态控制
        self.first_move = True    # 首次运动标志
        self.initial_pos = None   # 初始反馈位置
        self.current_target = None # 当前目标位置
        self.moving_to_max = True # 运动方向标志
        
        # 关节状态
        self.current_joint_pos = [float('nan')] * 8
        
        # ROS接口
        self.pub = self.node.create_publisher(RobotCommand, '/bimaxArmCommandValues', 1)
        self.subscription = self.node.create_subscription(
            RobotState, '/bimaxArmStateValues', self.arm_state_callback, 1)
        self.timer = self.node.create_timer(0.01, self.main)  # 100Hz控制频率
        self.start_time = self.node.get_clock().now().nanoseconds / 1e9

    def arm_state_callback(self, msg):
        """更新关节位置状态"""
        for i in range(8):
            if not np.isnan(msg.motor_state[i].q):
                self.current_joint_pos[i] = msg.motor_state[i].q
        # 捕获初始位置 (仅第一次有效)
        if self.first_move and not np.isnan(msg.motor_state[1].q):
            self.initial_pos = msg.motor_state[1].q
            self.node.get_logger().info(f"初始位置已捕获: {self.initial_pos:.3f} rad")

    def main(self):
        # 等待初始位置就绪
        if self.initial_pos is None:
            self.node.get_logger().warn("等待关节位置初始化...", throttle_duration_sec=1)
            return
        
        current_time = self.node.get_clock().now().nanoseconds / 1e9 - self.start_time
        
        # 第一阶段：从初始位置过渡到运动起点
        if self.first_move:
            transition_time = min(1.0, current_time)  # 过渡时间1秒
            blend_ratio = min(1.0, transition_time / 1.0)
            
            # 选择最近的端点作为运动起点
            start_pos = self.max_pos if abs(self.initial_pos - self.max_pos) < abs(self.initial_pos - self.min_pos) else self.min_pos
            self.current_target = (1 - blend_ratio) * self.initial_pos + blend_ratio * start_pos
            
            # 过渡完成标志
            if blend_ratio >= 1.0:
                self.first_move = False
                self.start_time = self.node.get_clock().now().nanoseconds / 1e9
                self.moving_to_max = (start_pos == self.min_pos)  # 设置初始运动方向
                self.node.get_logger().info("已进入线性往复运动模式")
        else:
            # 第二阶段：线性往复运动
            delta = self.speed * 0.01  # 每个控制周期的位移量 (100Hz控制频率)
            if self.moving_to_max:
                self.current_target += delta
                if self.current_target >= self.max_pos:
                    self.current_target = self.max_pos
                    self.moving_to_max = False
            else:
                self.current_target -= delta
                if self.current_target <= self.min_pos:
                    self.current_target = self.min_pos
                    self.moving_to_max = True
        
        # 安全限幅
        self.current_target = np.clip(self.current_target, self.min_pos, self.max_pos)
        
        # 构建控制指令
        msg = RobotCommand()
        msg.motor_command = [MotorCommand(mode=0, id=i) for i in range(8)]
        msg.motor_command[0].q = 0.12
        msg.motor_command[4].q = 0.12
        msg.motor_command[1].q = float(self.current_joint_pos[1]) 
        msg.motor_command[2].q =  float(self.current_target)
        msg.motor_command[5].q = 0.0
        msg.motor_command[6].q = 0.0   
        # 调试输出 (控制频率过高时可降低打印频率)
        if current_time % 0.1 < 0.01:  # 每0.1秒打印一次
            self.node.get_logger().info(
                f"目标位置: {self.current_target:.3f} rad | "
                f"方向: {'→ max' if self.moving_to_max else '← min'}"
            )
        
        self.pub.publish(msg)

def main(args=None):
    arm_tester = ArmTester()
    try:
        rclpy.spin(arm_tester.node)
    except KeyboardInterrupt:
        pass
    finally:
        arm_tester.node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()