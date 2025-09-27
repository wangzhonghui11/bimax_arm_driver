#!/usr/bin/env python3
import rclpy
import math
import numpy as np
from sensor_msgs.msg import JointState
from bimax_msgs.msg import RobotCommand, MotorCommand, RobotState
from run_bimax import *
from robot_model import *

class ArmTester:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('arm_tester')
        self.pub_task = self.node.create_publisher(RobotCommand, '/bimaxTaskCommandValues', 10)
        # 初始化当前关节角度（假设3个关节）
        self.current_joint_pos = np.zeros(8).tolist()  # [joint1, joint2, joint3]
        
        # 订阅当前关节状态
        self.subscription = self.node.create_subscription(
            RobotState,
            '/bimaxArmStateValues',
            self.arm_state_callback,
            10
        )
        
        # 发布控制指令
        self.pub = self.node.create_publisher(
            RobotCommand,
            '/bimaxArmCommandValues',
            10
        )
        
        # 参数设置
        self.amplitude = 0.5# 增量幅度（弧度）
        self.period = 1     # 周期（秒）
        self.start_time = self.node.get_clock().now().nanoseconds / 1e9
        
        # 定时器（100Hz）
        self.timer = self.node.create_timer(1.0 / 500, self.main)

    def arm_state_callback(self, msg):
        """更新当前关节角度"""
        for i in range(7):  # 假设只更新前两个关节
            if not np.isnan(msg.motor_state[i].q):
                self.current_joint_pos[i] = msg.motor_state[i].q

    def generate_incremental_angle(self, t):
        """生成增量角度（正弦波）"""
        omega = 2 * math.pi / self.period
        return self.amplitude * math.sin(omega * t)

    def main(self):
        """发布叠加增量后的目标角度"""
        current_time = self.node.get_clock().now().nanoseconds / 1e9 - self.start_time
        delta_angle = self.generate_incremental_angle(current_time)
        
        # 创建控制指令
        msg = RobotCommand()
        for i in range(8):  # 假设8个电机
            sub_msg = MotorCommand()
            sub_msg.id = i
            msg.motor_command.append(sub_msg)

        """主函数"""
        # 示例：使用自定义的初始关节位置
        initial_joint1 = 0.1  # m
        initial_joint2 = 60.0  # 度
        initial_joint3 = -60.0  # 度
        
        controller = BimaxController()
        # ros = ArmTester()
        #sub
        initial_joint1 = self.current_joint_pos[0]
        initial_joint2 = self.current_joint_pos[1]
        initial_joint3 = self.current_joint_pos[2]

        try:
            final_joint1, final_joint2, final_joint3 = controller.run(
                joint1_pos=initial_joint1,
                joint2_angle=initial_joint2,
                joint3_angle=initial_joint3
            )
            print(f"\n最终关节位置: 关节1={final_joint1:.3f}m, 关节2={final_joint2:.1f}°, 关节3={final_joint3:.1f}°")
            #pub
            # 在当前位置基础上叠加增量（示例：仅控制关节1和2）
            msg.motor_command[0].q = final_joint1 
            msg.motor_command[1].q = final_joint2 
            msg.motor_command[2].q = final_joint3 
            self.pub.publish(msg)
        except KeyboardInterrupt:
            print("\n程序被用户中断")
        except Exception as e:
            print(f"程序运行出错: {e}")
        finally:
            print("程序结束")
        
        

        # 在当前位置基础上叠加增量（示例：仅控制关节1和2）
        #print(self.current_joint_pos[1])
        #msg.motor_command[1].q = self.current_joint_pos[0] + delta_angle
        msg.motor_command[1].q = self.current_joint_pos[1] + delta_angle
        msg.motor_command[2].q = self.current_joint_pos[2] + delta_angle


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