#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import sys
import time
import threading
import math
import numpy as np
from typing import Optional, Tuple
from run import ArmTester
from bimax_msgs.msg import RobotCommand, MotorCommand, RobotState
# 导入机器人模型
try:
    from robot_model import create_bimax_model
    ROBOT_MODEL_AVAILABLE = True
except ImportError:
    print("警告: robot_model.py 不可用，mop状态将使用简化实现")
    ROBOT_MODEL_AVAILABLE = False

class BimaxController():
    def __init__(self,joint1_pos: float = 0.1, joint2_angle: float = 80.0, joint3_angle: float = -80.0):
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
        self.test=ArmTester()
        # 关节控制参数 - 使用传入的初始值
        self.joint1_pos = joint1_pos  # 关节1当前位置 (m)
        self.joint2_angle = joint2_angle  # 关节2当前角度 (度)
        self.joint3_angle = joint3_angle  # 关节3当前角度 (度)
        # 初始位置（重置目标）
        self.initial_joint1_pos = 0.10
        self.initial_joint2_angle = 60.0
        self.initial_joint3_angle = -60.0
        
        # 初始化机器人模型（如果可用）
        if ROBOT_MODEL_AVAILABLE:
            self.robot_model = create_bimax_model(arm_lengths=(0.239, 0.296))
        else:
            self.robot_model = None
        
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
        self.test.pub.publish(msg)

        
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
        self.test.pub_task.publish(msg)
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
        self.test.pub_task.publish(msg)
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
        
    def run(self, joint1_pos: float = 0.1, joint2_angle: float = 80.0, joint3_angle: float = -80.0):
        """主运行函数"""
        # 设置初始关节位置
        #  = joint1_pos
        # self.joint2_angle = joint2_angle
        # self.joint3_angle = joint3_angle
                #sub
        self.joint1_pos = self.test.current_joint_pos[0]
        self.joint2_angle = self.test.current_joint_pos[1]/3.14159*180.
        self.joint3_angle = self.test.current_joint_pos[2]/3.14159*180.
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

def main():
    """主函数"""
    # 示例：使用自定义的初始关节位置
    initial_joint1 = 0.11  # m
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
        print("程序结束")

if __name__ == "__main__":
    main()