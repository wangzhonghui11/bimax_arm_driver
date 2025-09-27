#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import time
import threading
import math
import numpy as np
from typing import Optional, Tuple
from rclpy.node import Node
from run import ArmTester
from rclpy.action import ActionServer
from bimax_msgs.msg import RobotCommand, MotorCommand, RobotState
from bimax_msgs.action import Bimax
from rclpy.callback_groups import ReentrantCallbackGroup
import rclpy
# 导入机器人模型
try:
    from robot_model import create_bimax_model
    ROBOT_MODEL_AVAILABLE = True
except ImportError:
    print("警告: robot_model.py 不可用，mop状态将使用简化实现")
    ROBOT_MODEL_AVAILABLE = False

class BimaxController(Node):
    def __init__(self,joint1_pos: float = 0.1, joint2_angle: float = 80.0, joint3_angle: float = -80.0):
        super().__init__('bimax_controller')
                # 创建回调组（必须在节点创建后立即初始化）
        self.running = True
        self.current_state = "enter"
        self.state_mapping = {
            "0": "enter",
            "1": "extend", 
            "2": "initial",
            "3": "mop",
            "4": "reset",
            "5": "exit"
        }

        #self.test=ArmTester()
        # 关节控制参数 - 使用传入的初始值
        self.joint1_pos = joint1_pos  # 关节1当前位置 (m)
        self.joint2_angle = joint2_angle  # 关节2当前角度 (度)
        self.joint3_angle = joint3_angle  # 关节3当前角度 (度)
        # 初始位置（重置目标）
        self.initial_joint1_pos = 0.10
        self.initial_joint2_angle = 60.0
        self.initial_joint3_angle = -60.0
        self.handle = None  # 必须添加
        # 初始化当前关节角度（假设3个关节）
        self.current_joint_pos = np.zeros(8).tolist()  # [joint1, joint2, joint3]
         # 创建发布器
        self.pub = self.create_publisher(RobotCommand, '/bimaxArmCommandValues', 10)
        self.pub_task = self.create_publisher(RobotCommand, '/bimaxTaskCommandValues', 10)
        # 初始化机器人模型（如果可用）
        if ROBOT_MODEL_AVAILABLE:
            self.robot_model = create_bimax_model(arm_lengths=(0.239, 0.296))
        else:
            self.robot_model = None
        # Action Server
        # self._action_server = ActionServer(
        #     self,
        #     Bimax,
        #     'bimax_control',
        #     callback_group=self._callback_group)  # 使用预定义的回调组)
    def ReentrantCallbackGroup(self, goal_handle):
        """处理Action请求"""
        result = BimaxResult()
        
        try:
            if goal_handle.command == "run":
                # 定义执行序列
                sequence = [
                    ("enter", 1),
                    ("extend", 2),
                    ("initial", 1),
                    ("mop", 0),
                    ("reset", 2),
                    ("exit", 1)
                ]
                self.run_sequence(sequence)
                result.success = True
                self.action_server.set_succeeded(result)
                
            elif goal_handle.command == "stop":
                self.running = False
                self._send_stop_command()
                result.success = True
                self.action_server.set_succeeded(result)
                
        except Exception as e:
            rospy.logerr(f"执行出错: {e}")
            result.success = False
            self.action_server.set_aborted(result)
    
    def _send_stop_command(self):
        """发送停止指令"""
        print("----stop-----")

    def send_joint_command(self, joint1_pos: float, joint2_angle: float, joint3_angle: float) -> Tuple[float, float, float]:
        """发送关节命令并返回当前位置"""
        # 模拟发送关节命令到硬件
        self.joint1_pos = joint1_pos
        self.joint2_angle = joint2_angle
        self.joint3_angle = joint3_angle
                # 创建控制指令
        msg = RobotCommand()
        for i in range(8):  # 假设8个电机
            sub_msg = MotorCommand()
            sub_msg.id = i
            msg.motor_command.append(sub_msg)

        print(f"发送关节命令: 关节1={joint1_pos:.3f}m, 关节2={joint2_angle:.1f}°, 关节3={joint3_angle:.1f}°")

        # 在当前位置基础上叠加增量（示例：仅控制关节1和2）
        msg.motor_command[0].q = self.joint1_pos
        msg.motor_command[1].q = self.joint2_angle/180.*3.14159 
        msg.motor_command[2].q = self.joint3_angle/180.*3.14159
        print(msg)
        #self.pub.publish(msg)

        
        return joint1_pos, joint2_angle, joint3_angle
    
    def state_enter(self):
        """进入状态处理"""
        print("执行: 进入状态")
        # TODO: 实现进入状态的具体功能
        time.sleep(1)
        
    def state_extend(self):
        """伸展状态处理 - 控制关节2和3"""
        print("执行: 伸展状态 - 控制关节2和3")
        print("关节2: 80° -> -50° (2秒)")
        print("关节3: -80° -> 0° (2秒)")
        self.joint1_pos = 0.10
        # 目标位置
        target_joint2 = -40.0  # 度
        target_joint3 = -30.0    # 度
        
        # 初始位置
        start_joint2 = 60.0
        start_joint3 = -60.0
        
        # 运动参数
        duration = 2.0  # 秒
        steps = 200     # 离散点数
        dt = duration / steps  # 时间间隔
        
        print(f"开始运动: {steps}个点, 每点{dt:.3f}秒")
        
        for i in range(steps + 1):
            # 计算插值比例 (0到1)
            t = i / steps
            
            # 线性插值计算当前位置
            current_joint2 = start_joint2 + t * (target_joint2 - start_joint2)
            current_joint3 = start_joint3 + t * (target_joint3 - start_joint3)
            
            # 发送关节命令
            self.send_joint_command(self.joint1_pos, current_joint2, current_joint3)
            
            # 等待到下一个时间点
            if i < steps:  # 最后一步不需要等待
                time.sleep(dt)
        
        print("伸展状态完成")
        
    def state_initial(self):
        """初始化状态处理 - 控制关节1"""
        print("执行: 初始化状态 - 控制关节1")
        print("关节1: 0.1m -> 0.05m (1秒)")
        
        # 目标位置
        target_joint1 = 0.035  # m
        
        # 初始位置
        start_joint1 = 0.10
        
        # 运动参数
        duration = 1.0  # 秒
        steps = 100     # 离散点数
        dt = duration / steps  # 时间间隔
        
        print(f"开始运动: {steps}个点, 每点{dt:.3f}秒")
        
        for i in range(steps + 1):
            # 计算插值比例 (0到1)
            t = i / steps
            
            # 线性插值计算当前位置
            current_joint1 = start_joint1 + t * (target_joint1 - start_joint1)
            
            # 发送关节命令
            self.send_joint_command(current_joint1, self.joint2_angle, self.joint3_angle)
            
            # 等待到下一个时间点
            if i < steps:  # 最后一步不需要等待
                time.sleep(dt)
        
        print("初始化状态完成")
        
    def state_mop(self):
        """拖地状态处理 - 末端擦拭动作"""
        print("执行: 拖地状态 - 末端擦拭动作")
        print("末端轨迹: x=0.25m, y在-0.1m到0.1m之间来回擦拭")
        print("持续循环运行，按Ctrl+C中断后选择新状态")
        msg = RobotCommand()
        
        # 正确创建MotorCommand实例
        motor1 = MotorCommand()
        motor1.dq = 0.6      
        motor2 = MotorCommand()
        motor3 = MotorCommand()        
        msg.motor_command = [motor1, motor2, motor3]                
        #self.pub_task.publish(msg)
        if not ROBOT_MODEL_AVAILABLE:
            print("警告: 机器人模型不可用，使用简化实现")
            self._state_mop_simple()
            return
        
        # 擦拭参数
        x_pos = 0.25  # 固定的x位置
        y_start = -0.1  # y起始位置
        y_end = 0.1     # y结束位置
        steps_per_cycle = 50  # 每个循环的步数
        
        print(f"开始持续擦拭循环，每个循环{steps_per_cycle}步")
        
        cycle_count = 0
        try:
            while self.current_state == "mop":
                cycle_count += 1
                print(f"开始第 {cycle_count} 个擦拭循环")
                
                # 正向擦拭 (y从-0.1到0.1)
                for i in range(steps_per_cycle + 1):
                    t = i / steps_per_cycle
                    y_pos = y_start + t * (y_end - y_start)
                    
                    # 使用逆运动学求解关节角度
                    target_pos = np.array([x_pos, y_pos])
                    joint_angles = self.robot_model.inverse_kinematics(target_pos)
                    
                    # 转换为角度
                    joint2_angle = np.degrees(joint_angles[0].item())
                    joint3_angle = np.degrees(joint_angles[1].item())
                    
                    # 发送关节命令
                    self.send_joint_command(self.joint1_pos, joint2_angle, joint3_angle)
                    
                    # 短暂等待
                    time.sleep(0.02)  # 20ms间隔
                
                # 反向擦拭 (y从0.1到-0.1)
                for i in range(steps_per_cycle + 1):
                    t = i / steps_per_cycle
                    y_pos = y_end - t * (y_end - y_start)
                    
                    # 使用逆运动学求解关节角度
                    target_pos = np.array([x_pos, y_pos])
                    joint_angles = self.robot_model.inverse_kinematics(target_pos)
                    
                    # 转换为角度
                    joint2_angle = np.degrees(joint_angles[0].item())
                    joint3_angle = np.degrees(joint_angles[1].item())
                    
                    # 发送关节命令
                    self.send_joint_command(self.joint1_pos, joint2_angle, joint3_angle)
                    
                    # 短暂等待
                    time.sleep(0.02)  # 20ms间隔
                    
        except KeyboardInterrupt:
            print("\n检测到中断，停止mop状态")
            return
        
        print("拖地状态完成")
    
    def _state_mop_simple(self):
        """简化的拖地实现（当机器人模型不可用时使用）"""
        print("使用简化拖地实现")
        print("持续循环运行，按Ctrl+C中断后选择新状态")
        
        # 简化的关节角度变化
        joint2_range = np.linspace(-30, 30, 50)  # 关节2角度范围
        joint3_range = np.linspace(-20, 20, 50)  # 关节3角度范围
        
        cycle_count = 0
        try:
            while self.current_state == "mop":
                cycle_count += 1
                print(f"简化擦拭循环 {cycle_count}")
                
                # 正向运动
                for i in range(len(joint2_range)):
                    joint2_angle = joint2_range[i]
                    joint3_angle = joint3_range[i]
                    self.send_joint_command(self.joint1_pos, joint2_angle, joint3_angle)
                    time.sleep(0.02)
                
                # 反向运动
                for i in range(len(joint2_range) - 1, -1, -1):
                    joint2_angle = joint2_range[i]
                    joint3_angle = joint3_range[i]
                    self.send_joint_command(self.joint1_pos, joint2_angle, joint3_angle)
                    time.sleep(0.02)
                    
        except KeyboardInterrupt:
            print("\n检测到中断，停止简化mop状态")
            return
        
    def state_exit(self):
        """退出状态处理"""
        print("执行: 退出状态")
        msg = RobotCommand()
        # 正确创建MotorCommand实例
        motor1 = MotorCommand()
        motor1.dq = 0.0      
        motor2 = MotorCommand()
        motor3 = MotorCommand()        
        msg.motor_command = [motor1, motor2, motor3]                
        #self.pub_task.publish(msg)
        # TODO: 实现退出状态的具体功能
        time.sleep(1)
        self.running = False
        
    def state_reset(self):
        """重置状态处理 - 重置到初始位置"""
        print("执行: 重置状态 - 重置到初始位置")
        print(f"关节1: {self.joint1_pos:.3f}m -> {self.initial_joint1_pos:.3f}m (2秒)")
        print(f"关节2: {self.joint2_angle:.1f}° -> {self.initial_joint2_angle:.1f}° (2秒)")
        print(f"关节3: {self.joint3_angle:.1f}° -> {self.initial_joint3_angle:.1f}° (2秒)")
        
        # 目标位置（初始位置）
        target_joint1 = self.initial_joint1_pos
        target_joint2 = self.initial_joint2_angle
        target_joint3 = self.initial_joint3_angle
        
        # 初始位置（当前位置）
        start_joint1 = self.joint1_pos
        start_joint2 = self.joint2_angle
        start_joint3 = self.joint3_angle
        
        # 运动参数
        duration = 2.0  # 秒
        steps = 200     # 离散点数
        dt = duration / steps  # 时间间隔
        
        print(f"开始重置运动: {steps}个点, 每点{dt:.3f}秒")
        
        for i in range(steps + 1):
            # 计算插值比例 (0到1)
            t = i / steps
            
            # 线性插值计算当前位置
            current_joint1 = start_joint1 + t * (target_joint1 - start_joint1)
            current_joint2 = start_joint2 + t * (target_joint2 - start_joint2)
            current_joint3 = start_joint3 + t * (target_joint3 - start_joint3)
            
            # 发送关节命令
            self.send_joint_command(current_joint1, current_joint2, current_joint3)
            
            # 等待到下一个时间点
            if i < steps:  # 最后一步不需要等待
                time.sleep(dt)
        
        print("重置状态完成")
        
    def run_sequence(self, sequence):
        """按顺序执行预定义的状态序列"""
        print("=== 开始执行预定义序列 ===")
        print("序列:", sequence)
        
        # 创建线程来执行序列
        sequence_thread = threading.Thread(target=self._execute_sequence, args=(sequence,))
        sequence_thread.start()
        
        # 主线程继续运行，可以接收用户输入
        while self.running:
            time.sleep(0.1) 
    def _execute_sequence(self, sequence):
        """内部方法，实际执行序列"""
        for state, duration in sequence:
            if not self.running:
                break
                
            self.current_state = state
            print(f"\n=== 切换到状态: {state} ===")
            
            if state == "mop":
                # mop状态特殊处理，无限循环
                self.state_mop()
            else:
                # 其他状态执行固定时间
                self._execute_state_with_duration(state, duration)  

    def _execute_state_with_duration(self, state, duration):
        """执行指定状态固定时间"""
        start_time = time.time()
        
        # 执行状态对应的函数
        if state == "enter":
            self.state_enter()
        elif state == "extend":
            self.state_extend()
        elif state == "initial":
            self.state_initial()
        elif state == "reset":
            self.state_reset()
        elif state == "exit":
            self.state_exit()
            return
        
        # 等待剩余时间
        elapsed = time.time() - start_time
        remaining = max(0, duration - elapsed)
        if remaining > 0:
            time.sleep(remaining)

def main(args=None):
    rclpy.init(args=args)
    # 示例：使用自定义的初始关节位置
    initial_joint1 = 0.10  # m
    initial_joint2 = 60.0  # 度
    initial_joint3 = -60.0  # 度

    try:
        controller = BimaxController()
        executor = MultiThreadedExecutor()
        executor.add_node(controller)
        executor.spin()
        print(f"\n最终关节位置: 关节1={final_joint1:.3f}m, 关节2={final_joint2:.1f}°, 关节3={final_joint3:.1f}°")
    except KeyboardInterrupt:
        print("\n程序被用户中断")
    except Exception as e:
        print(f"程序运行出错: {e}")
    finally:
        print("程序结束")

if __name__ == "__main__":
    main()