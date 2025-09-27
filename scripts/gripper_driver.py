#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from std_srvs.srv import SetBool
import Jetson.GPIO as GPIO
import time

class GripperService(Node):
    def __init__(self):
        super().__init__('gripper_service')
        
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
        
        # GPIO初始化
        GPIO.setmode(GPIO.BOARD)
        GPIO.setup(self.gripper_open_pin1, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(self.gripper_open_pin2, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(self.gripper_close_pin3, GPIO.OUT, initial=GPIO.LOW)
        GPIO.setup(self.gripper_close_pin4, GPIO.OUT, initial=GPIO.LOW)
        
        # ROS服务
        self.srv = self.create_service(
            SetBool,
            'gripper_control',
            self.handle_gripper_control)
        
        self.get_logger().info(f'''
夹爪控制服务已启动
硬件参数：
  死区时间 = {self.dead_time}s
  信号脉宽 = {self.pulse_width}s
  最小间隔 = {self.min_interval}s
''')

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

    def __del__(self):
        GPIO.cleanup()
        self.get_logger().info('硬件资源已安全释放')

def main(args=None):
    rclpy.init(args=args)
    node = GripperService()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info('手动终止服务')
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()