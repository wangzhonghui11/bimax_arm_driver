#!/usr/bin/env python3
# coding:UTF-8
from time import sleep
import rclpy
from rclpy.node import Node
import Jetson.GPIO as GPIO
from bimax_msgs.msg import RobotState, MotorState, RobotCommand, MotorCommand
from std_srvs.srv import SetBool
import time

class LeftHandDriver(Node):
    def __init__(self):
        super().__init__('left_hand_driver_node')
        
        # Jetson Orin GPIO配置（BOARD编号模式）
        self.gpio_pwm = 29      # 物理引脚29
        self.gpio_magnet = [31, 33]  # 物理引脚31和33
        # 硬件参数配置
        self.gripper_open_pin1 = 7    # 开启信号线1
        self.gripper_open_pin2 = 15   # 开启信号线2 
        self.gripper_close_pin3 = 16  # 关闭信号线1
        self.gripper_close_pin4 = 32  # 关闭信号线2
        
        # 时序参数（单位：秒）
        self.dead_time = 0.02         # 硬件死区时间（防止短路）
        self.pulse_width = 0.4      # 有效信号脉宽
        self.min_interval = 1      # 最小动作间隔
        
        # 状态变量
        self.last_operation_time = 0
               # 使用BOARD编号模式
        GPIO.setmode(GPIO.BOARD)
        GPIO.setwarnings(False)

        GPIO.setup(self.gripper_open_pin1, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(self.gripper_open_pin2, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(self.gripper_close_pin3, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(self.gripper_close_pin4, GPIO.OUT, initial=GPIO.LOW)
        

        
        self.get_logger().info(f'''
                夹爪控制服务已启动
                硬件参数：
                死区时间 = {self.dead_time}s
                信号脉宽 = {self.pulse_width}s
                最小间隔 = {self.min_interval}s
                ''')
                
        
        # 初始化GPIO
        GPIO.setup(self.gpio_pwm, GPIO.OUT,initial=GPIO.LOW)
        GPIO.setup(self.gpio_magnet[0], GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(self.gpio_magnet[1], GPIO.OUT, initial=GPIO.LOW)
        
        # Jetson Orin不支持硬件PWM，使用简单高低电平控制
        self.pwm_enabled = False
        self.current_duty = 0.0

        # ROS2通信初始化
        self.create_subscription(RobotCommand, '/bimaxTaskCommandValues', self.handle_command, 10)
        self.pub = self.create_publisher(RobotState, '/bimaxTaskStateValues', 10)
        self.create_service(SetBool, 'toggle_switch', self.control_magnet_callback)
        # ROS服务
        self.srv = self.create_service(
            SetBool,
            'gripper_control',
            self.handle_gripper_control)

    def handle_gripper_control(self, request, response):
        try:
            current_time = time.time()
            
            # 防止操作过于频繁
            if current_time - self.last_operation_time < self.min_interval:
                response.success = False
                response.message = f"操作过于频繁，请等待{self.min_interval:.2f}秒"
                return response
                
            start_time = time.perf_counter()  # 高精度计时
            
            if request.data:
                self._send_control_pulse(open=True)
                self.get_logger().info(f'开启完成 | 耗时:{(time.perf_counter()-start_time)*1000:.1f}ms')
            else:
                self._send_control_pulse(open=False)
                self.get_logger().info(f'关闭完成 | 耗时:{(time.perf_counter()-start_time)*1000:.1f}ms')
            
            self.last_operation_time = current_time
            response.success = True
            response.message = "Success"
            
        except Exception as e:
            self.get_logger().error(f'控制异常: {str(e)}')
            response.success = False
            response.message = str(e)
        
        return response  


    def handle_command(self, msg):
        if len(msg.motor_command) != 3:
            self.get_logger().warn("Command length error")
        else:
            if msg.motor_command[0].dq != 0:
                self.pwm_enabled = True
                duty = max(0, min(100, round(msg.motor_command[0].dq * 100)))
                # 简单高低电平控制替代PWM
                GPIO.output(self.gpio_pwm, GPIO.HIGH if duty > 50 else GPIO.LOW)
                self.current_duty = duty
                self.get_logger().info(f"PWM模拟设置: {'HIGH' if duty > 50 else 'LOW'}")
            else:
                self.pwm_enabled = False
                GPIO.output(self.gpio_pwm, GPIO.LOW)

    def control_magnet_callback(self, request, response):
        try:
            self.get_logger().info(f"电磁铁控制请求: {'激活' if request.data else '关闭'}")
            
            if request.data:
                GPIO.output(self.gpio_magnet[0], GPIO.LOW)
                GPIO.output(self.gpio_magnet[1], GPIO.LOW)
                sleep(0.5)
                GPIO.output(self.gpio_magnet[0], GPIO.HIGH)
                GPIO.output(self.gpio_magnet[1], GPIO.LOW)
            else:
                GPIO.output(self.gpio_magnet[0], GPIO.LOW)
                GPIO.output(self.gpio_magnet[1], GPIO.LOW)
                sleep(0.5)
                GPIO.output(self.gpio_magnet[0], GPIO.LOW)
                GPIO.output(self.gpio_magnet[1], GPIO.HIGH)
            
            response.success = True
            response.message = "电磁铁状态已切换"
            return response
            
        except Exception as e:
            self.get_logger().error(f"控制电磁铁时出错: {str(e)}")
            response.success = False
            response.message = f"控制失败: {str(e)}"
            return response
    def _send_control_pulse(self, open: bool):
        """高精度脉冲控制（硬件级时序）"""
        # 阶段1：进入死区（所有引脚置低）
        GPIO.output(self.gripper_open_pin1, GPIO.LOW)
        GPIO.output(self.gripper_open_pin2, GPIO.LOW)
        GPIO.output(self.gripper_close_pin3, GPIO.LOW)
        GPIO.output(self.gripper_close_pin4, GPIO.LOW)
        self._busy_wait(self.dead_time)
        
        # 阶段2：发送有效脉冲
        if open:
            GPIO.output(self.gripper_close_pin3, GPIO.LOW)
            GPIO.output(self.gripper_close_pin4, GPIO.LOW)
            GPIO.output(self.gripper_open_pin1, GPIO.HIGH)
            GPIO.output(self.gripper_open_pin2, GPIO.HIGH)
            self._busy_wait(self.pulse_width)
        else:
            GPIO.output(self.gripper_open_pin1, GPIO.LOW)
            GPIO.output(self.gripper_open_pin2, GPIO.LOW)
            GPIO.output(self.gripper_close_pin3, GPIO.HIGH)
            GPIO.output(self.gripper_close_pin4, GPIO.HIGH)
            self._busy_wait(self.pulse_width+0.5)
        
        # 阶段3：恢复安全状态
        GPIO.output(self.gripper_open_pin1, GPIO.LOW)
        GPIO.output(self.gripper_open_pin2, GPIO.LOW)
        GPIO.output(self.gripper_close_pin3, GPIO.LOW)
        GPIO.output(self.gripper_close_pin4, GPIO.LOW)

    def _busy_wait(self, delay: float):
        """硬件级精确延时（避免系统调度影响）"""
        start = time.perf_counter()
        while time.perf_counter() - start < delay:
            pass


    def publish_state(self):
        msg = RobotState()
        msg.motor_num = 3
        motor1 = MotorState()
        motor1.dq = self.current_duty / 100.0 if self.pwm_enabled else 0.0
        msg.motor_state.append(motor1)
        msg.motor_state.append(MotorState())
        msg.motor_state.append(MotorState())
        self.pub.publish(msg)

    def cleanup(self):
        GPIO.cleanup()
        self.destroy_node()

def main(args=None):
    rclpy.init(args=args)
    node = LeftHandDriver()
    
    try:
        node.create_timer(0.1, node.publish_state)
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Keyboard interrupt received")
    except Exception as e:
        node.get_logger().error(f"Node error: {e}")
    finally:
        node.cleanup()
        rclpy.shutdown()

if __name__ == "__main__":
    main()