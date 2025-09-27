#!/usr/bin/env python3
<<<<<<< HEAD
# -*- coding: utf-8 -*-

import sys
import time
import threading
import math
import numpy as np
from typing import Optional, Tuple
import rclpy
from rclpy.node import Node
from bimax_msgs.msg import RobotCommand, RobotState, MotorCommand, MotorState
from sensor_msgs.msg import JointState

# 导入机器人模型
try:
    from robot_model import create_bimax_model
    ROBOT_MODEL_AVAILABLE = True
except ImportError:
    print("警告: robot_model.py 不可用，mop状态将使用简化实现")
    ROBOT_MODEL_AVAILABLE = False

class BimaxController(Node):
    def __init__(self, joint1_pos: float = 0.1, joint2_angle: float = 80.0, joint3_angle: float = -80.0):
        super().__init__('bimax_controller')
        self.running = True
        self.current_state = "initial"
        self.state_mapping = {
            "0": "enter",
            "1": "extend", 
            "2": "initial",
            "3": "mop",
            "4": "reset",
            "5": "exit"
        }
        
        # 关节控制参数 - 使用传入的初始值
        self.joint1_pos = joint1_pos  # 关节1当前位置 (m)
        self.joint2_angle = joint2_angle  # 关节2当前角度 (度)
        self.joint3_angle = joint3_angle  # 关节3当前角度 (度)
        
        # 初始位置（重置目标）
        self.initial_joint1_pos = 0.1
        self.initial_joint2_angle = 80.0
        self.initial_joint3_angle = -80.0
        
        # 初始化机器人模型（如果可用）
        if ROBOT_MODEL_AVAILABLE:
            self.robot_model = create_bimax_model(arm_lengths=(0.239, 0.296))
        else:
            self.robot_model = None

        # ROS2订阅和发布
        self.subscription = self.create_subscription(
=======
import rclpy
import math
import numpy as np
from sensor_msgs.msg import JointState
from bimax_msgs.msg import RobotCommand, MotorCommand, RobotState
import time
from collections import deque

class ArmTester:
    def __init__(self):
        rclpy.init()
        self.node = rclpy.create_node('arm_tester')
        
        # 初始化状态变量
        self.current_joint_pos = np.zeros(8).tolist()
        self.last_joint_pos = np.zeros(8).tolist()
        self.joint_velocities = np.zeros(8).tolist()
        self.last_time = self.node.get_clock().now().nanoseconds / 1e9
        self.initial_positions = None  # 用于存储初始位置
        self.has_initial_positions = False  # 标记是否已获取初始位置
        
        # 数据记录
        self.time_history = deque(maxlen=1000)
        self.pos_history = deque(maxlen=1000)
        self.vel_history = deque(maxlen=1000)
        self.target_pos_history = deque(maxlen=1000)
        self.target_vel_history = deque(maxlen=1000)
        
        # 性能指标
        self.avg_speed = 0.0
        self.max_error = 0.0
        self.rms_error = 0.0
        
        # ROS接口
        self.subscription = self.node.create_subscription(
>>>>>>> arm_test
            RobotState,
            '/bimaxArmStateValues',
            self.arm_state_callback,
            10
        )
        
<<<<<<< HEAD
        self.pub = self.create_publisher(
=======
        self.pub = self.node.create_publisher(
>>>>>>> arm_test
            RobotCommand,
            '/bimaxArmCommandValues',
            10
        )
<<<<<<< HEAD

        # 当前关节状态存储
        self.current_joint_pos = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]  # 8个关节位置
        self.current_joint_vel = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]  # 8个关节速度
        self.current_joint_eff = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0]  # 8个关节力矩

    def arm_state_callback(self, msg):
        """处理接收到的关节状态消息"""
        for i in range(min(8, len(msg.motor_state))):
            self.current_joint_pos[i] = msg.motor_state[i].q
            self.current_joint_vel[i] = msg.motor_state[i].dq
            self.current_joint_eff[i] = msg.motor_state[i].tau

    def send_joint_command(self, joint1_pos: float, joint2_angle: float, joint3_angle: float) -> Tuple[float, float, float]:
        """发送关节命令到ROS2话题"""
        # 创建控制指令
        msg = RobotCommand()
        for i in range(8):  # 假设8个电机
            sub_msg = MotorCommand()
            sub_msg.id = i
            msg.motor_command.append(sub_msg)
        
        # 在当前位置基础上叠加增量（示例：仅控制关节1和2）
        msg.motor_command[1].q = self.current_joint_pos[1] + joint1_pos
        msg.motor_command[2].q = self.current_joint_pos[2] + joint2_angle
        msg.motor_command[3].q = self.current_joint_pos[3] + joint3_angle
        
        # 更新本地存储的关节位置
        self.joint1_pos = joint1_pos
        self.joint2_angle = joint2_angle
        self.joint3_angle = joint3_angle
        
        # 发布消息
        self.pub.publish(msg)
        
        return joint1_pos, joint2_angle, joint3_angle

    # 保留原有的状态处理函数...
    def get_state(self) -> str:
        """从键盘获取状态输入"""
        print("\n=== Bimax 机械臂控制 ===")
        print("请选择状态:")
        print("0 - enter (进入)")
        print("1 - extend (伸展) - 控制关节2,3")
        print("2 - initial (初始化) - 控制关节1")
        print("3 - mop (拖地) - 末端擦拭动作")
        print("4 - reset (重置) - 重置到初始位置")
        print("5 - exit (退出)")
        print("当前状态:", self.current_state)
        print(f"当前关节位置: 关节1={self.joint1_pos:.3f}m, 关节2={self.joint2_angle:.1f}°, 关节3={self.joint3_angle:.1f}°")
        
        try:
            key = input("请输入选择 (0-5): ").strip()
            if key in self.state_mapping:
                new_state = self.state_mapping[key]
                print(f"状态切换: {self.current_state} -> {new_state}")
                return new_state
            else:
                print("无效输入，保持当前状态")
                return self.current_state
        except KeyboardInterrupt:
            print("\n程序被中断")
            return "exit"
        except EOFError:
            print("\n程序被中断")
            return "exit"

    # 保留其他状态处理函数 (state_enter, state_extend, state_initial, state_mop, _state_mop_simple, state_exit, state_reset)

    def run(self, joint1_pos: float = 0.1, joint2_angle: float = 80.0, joint3_angle: float = -80.0):
        """主运行函数"""
        # 设置初始关节位置
        self.joint1_pos = joint1_pos
        self.joint2_angle = joint2_angle
        self.joint3_angle = joint3_angle
        
        print("Bimax 机械臂控制系统启动...")
        print(f"初始关节位置: 关节1={joint1_pos:.3f}m, 关节2={joint2_angle:.1f}°, 关节3={joint3_angle:.1f}°")
        
        while self.running:
            # 获取当前状态
            state = self.get_state()
            self.current_state = state
            
            # 根据状态执行相应操作
            if state == "enter":
                self.state_enter()
            elif state == "extend":
                self.state_extend()
            elif state == "initial":
                self.state_initial()
            elif state == "mop":
                # mop状态需要持续运行，直到状态改变
                self.state_mop()
                # 如果mop状态被中断，继续主循环
                continue
            elif state == "exit":
                self.state_exit()
                break
            elif state == "reset":
                self.state_reset()
            else:
                print(f"未知状态: {state}")
                
        print("Bimax 机械臂控制系统已关闭")
        
        # 返回最终的关节位置
        return self.joint1_pos, self.joint2_angle, self.joint3_angle

def main(args=None):
    """主函数"""
    rclpy.init(args=args)
    
    # 示例：使用自定义的初始关节位置
    initial_joint1 = 0.15  # m
    initial_joint2 = 60.0  # 度
    initial_joint3 = -60.0  # 度
    
    controller = BimaxController()
    try:
        final_joint1, final_joint2, final_joint3 = controller.run(
            joint1_pos=initial_joint1,
            joint2_angle=initial_joint2,
            joint3_angle=initial_joint3
        )
        print(f"\n最终关节位置: 关节1={final_joint1:.3f}m, 关节2={final_joint2:.1f}°, 关节3={final_joint3:.1f}°")
    except KeyboardInterrupt:
        print("\n程序被用户中断")
    except Exception as e:
        print(f"程序运行出错: {e}")
    finally:
        controller.destroy_node()
        rclpy.shutdown()
        print("程序结束")

if __name__ == "__main__":
=======
        
        # 轨迹参数
        self.amplitude = 0.5    # 正弦波幅度（弧度）
        self.period = 3.0       # 周期（秒）
        self.start_time = None  # 将在获取初始位置后初始化
        
        # 控制定时器
        self.timer = self.node.create_timer(1.0 / 100, self.main)

    def arm_state_callback(self, msg):
        """更新当前关节角度并计算速度"""
        current_time = self.node.get_clock().now().nanoseconds / 1e9
        dt = current_time - self.last_time
        
        # 如果是第一次获取位置，记录初始值
        if not self.has_initial_positions:
            self.initial_positions = [msg.motor_state[i].q for i in range(7)]
            self.has_initial_positions = True
            self.start_time = current_time  # 开始计时
            print(f"初始位置已记录: {self.initial_positions}")
        
        for i in range(7):
            if not np.isnan(msg.motor_state[i].q):
                self.last_joint_pos[i] = self.current_joint_pos[i]
                self.current_joint_pos[i] = msg.motor_state[i].q
                
                # 计算速度（仅在已获取初始位置后进行）
                if self.has_initial_positions:
                    elapsed = current_time - self.start_time
                    omega = 2 * math.pi / self.period
                    self.joint_velocities[i] = self.amplitude * omega * math.cos(omega * elapsed)
        
        self.last_time = current_time

    def generate_trajectory(self, t):
        """基于初始位置生成正弦轨迹"""
        if not self.has_initial_positions:
            return 0.0, 0.0  # 如果还没有初始位置，返回零
        
        omega = 2 * math.pi / self.period
        # 在初始位置基础上叠加正弦运动
        target_pos = self.initial_positions[1] + self.amplitude * math.sin(omega * t)
        target_vel = self.amplitude * omega * math.cos(omega * t)
        return target_pos, target_vel

    def main(self):
        """主控制循环"""
        if not self.has_initial_positions:
            return  # 等待获取初始位置
        
        current_time = self.node.get_clock().now().nanoseconds / 1e9 - self.start_time
        
        # 生成目标轨迹
        target_pos, target_vel = self.generate_trajectory(current_time)
        
        # 记录数据
        self.time_history.append(current_time)
        self.pos_history.append(self.current_joint_pos[1])
        self.vel_history.append(self.joint_velocities[1])
        self.target_pos_history.append(target_pos)
        self.target_vel_history.append(target_vel)
        
        # 创建控制指令
        msg = RobotCommand()
        for i in range(8):
            sub_msg = MotorCommand()
            sub_msg.id = i
            if i == 1:  # 以关节1为例
                sub_msg.q = target_pos
            msg.motor_command.append(sub_msg)
        print(target_pos)
        self.pub.publish(msg)

def main(args=None):
    arm_tester = ArmTester()
    try:
        rclpy.spin(arm_tester.node)
    except KeyboardInterrupt:
        arm_tester.calculate_performance()
        print("\n===== 最终性能报告 =====")
        print(f"运行时间: {arm_tester.node.get_clock().now().nanoseconds/1e9 - arm_tester.start_time:.2f}s")
        print(f"平均转速: {arm_tester.avg_speed:.4f} rad/s")
        print(f"最大跟踪误差: {arm_tester.max_error:.6f} rad")
        print(f"RMS跟踪误差: {arm_tester.rms_error:.6f} rad")
    finally:
        arm_tester.node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
>>>>>>> arm_test
    main()