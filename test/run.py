#!/usr/bin/env python3
import rclpy
import math
import numpy as np
from sensor_msgs.msg import JointState
from bimax_msgs.msg import RobotCommand, MotorCommand, RobotState

class ArmTester:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('arm_tester')
        self.pub_task = self.node.create_publisher(RobotCommand, '/bimaxTaskCommandValues', 1)
        # 初始化当前关节角度（假设3个关节）
        self.joint_pos_updated = False
        self.current_joint_pos = [float('nan')] * 8  # 用NaN表示未初始化
        
        # 订阅当前关节状态
        self.subscription = self.node.create_subscription(
            RobotState,
            '/bimaxArmStateValues',
            self.arm_state_callback,
            1
        )
        
        # 发布控制指令
        self.pub = self.node.create_publisher(
            RobotCommand,
            '/bimaxArmCommandValues',
            1
        )

        # 参数设置
        self.amplitude = 0.1# 增量幅度（弧度）
        self.period = 5     # 周期（秒）
        self.start_time = self.node.get_clock().now().nanoseconds / 1e9
        
        # 定时器（100Hz）
        self.timer = self.node.create_timer(1.0 / 100, self.main)

    def arm_state_callback(self, msg):
        """更新当前关节角度"""
        for i in range(4):  # 假设只更新前两个关节
            if not np.isnan(msg.motor_state[i].q):
                self.current_joint_pos[i] = msg.motor_state[i].q
        self.joint_pos_updated = True

    def generate_incremental_angle(self, t):
        """生成增量角度（正弦波）"""
        omega = 2 * math.pi / self.period
        return self.amplitude * math.sin(omega * t)

    def main(self):
        if not self.joint_pos_updated:
            self.node.get_logger().warn("等待关节位置初始化...")
            return
        """发布叠加增量后的目标角度"""
        current_time = self.node.get_clock().now().nanoseconds / 1e9 - self.start_time
        print("current_time:",current_time)
        delta_angle = self.generate_incremental_angle(current_time)
        
        # 创建控制指令
        msg = RobotCommand()
        for i in range(8):  # 假设8个电机
            sub_msg = MotorCommand()
            sub_msg.mode=0
            sub_msg.id = i
            msg.motor_command.append(sub_msg)
        #print(self.current_joint_pos[1])
        # 在当前位置基础上叠加增量（示例：仅控制关节1和2）
        #print(self.current_joint_pos[1])
        #msg.motor_command[1].q = self.current_joint_pos[0] + delta_angle
        target_pos = self.current_joint_pos[1] + delta_angle
        target_pos = np.clip(target_pos, 
                        self.current_joint_pos[1] - self.amplitude,
                        self.current_joint_pos[1] + self.amplitude)
        msg.motor_command[1].q= 0.3
        #msg.motor_command[2].q = self.current_joint_pos[2] + delta_angle
        print(target_pos)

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