#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
import math
from sensor_msgs.msg import JointState
from bimax_msgs.msg import RobotCommand, MotorCommand
import numpy as np
from bimax_msgs.msg import RobotState
from sensor_msgs.msg import JointState

L0 = 0.274
L1 = 0.175

currentLeftJointState = JointState()
currentLeftJointState.position = np.zeros(3).tolist()

def arm_state_callback(msg):
    for i in range(2):
        currentLeftJointState.position[i] = msg.motor_state[i+1].q if not np.isnan(msg.motor_state[i+1].q) else 0.0

def inverse_kinematics(p, qCurrint=None):
    x,y = p
    r_squared = x**2 + y**2
    cos_q1 = (r_squared - L0**2 - L1**2) / (- 2 * L0 * L1)

    if np.abs(cos_q1) > 1.0:
        return None  # 不可达

    q1_options = [np.arccos(cos_q1) - (np.pi / 2), (3 * np.pi / 2) - np.arccos(cos_q1)]
    solutions = []

    for q1 in q1_options:
        # k1 = L0 + L1 * np.sin(q1)
        # k2 = L1 * np.cos(q1)
        # q0 = np.arctan2(k2, -k1) - np.arctan2(y, -x)
        c1 = np.cos(q1)
        s1 = np.sin(q1)
        q0 = np.arctan2((y*L1*c1-x*L0-x*s1*L1) , (x*c1*L1+y*L0+y*s1*L1))
        solutions.append((q0, q1))

    if qCurrint is not None:
        # 加入靠近当前姿态的策略
        q0_cur, q1_cur = qCurrint
        def joint_distance(q):
            return np.hypot(q[0] - q0_cur, q[1] - q1_cur)
        solutions.sort(key=joint_distance)
        return solutions[0]  # 返回最靠近当前姿态的一个解
    else:
        return solutions  # 返回全部解

def sine(t):
    omega = 2 * math.pi / period
    return amplitude * math.sin(omega * t)

def triangle(t):
    phase = (t % period) / period
    return 4 * amplitude * abs(phase - 0.5) - amplitude

def square(t):
    omega = 2 * math.pi / period
    if math.sin(omega * t) > 1:
        return amplitude
    else:
        return -amplitude

def main():
    pub = node.create_publisher(JointState,'/device/control/lifter_driver',10)
    rate = node.create_rate(100)  # 50 Hz

    while rclpy.ok():
        current_time = node.get_clock().now().nanoseconds / 1e9 - start_time
        # pos = sine(current_time)
        pos = sine(current_time)

        msg = JointState()
        msg.header.stamp = node.get_clock().now()
        msg.name = ["joint1", "joint2"]  # 可根据你的机械臂实际命名调整
        msg.position = [pos, 0.0]        # joint1 固定为 0，joint2 正弦变化
        msg.velocity = []
        msg.effort = []

        pub.publish(msg)
        rate.sleep()

def arm_effort_test():
    current_time = node.get_clock().now().nanoseconds / 1e9 - start_time

    pos = sine(current_time)
    msg = RobotCommand()
    for i in range(8):
        subMsg = MotorCommand()
        subMsg.mode = 2
        subMsg.id = i
        msg.motor_command.append(subMsg)
    # pos = 0.1
    msg.motor_command[1].tau = pos

    pub.publish(msg)
    msg = JointState()
    msg.effort = [pos]
    pubCommand.publish(msg)
    # rate.sleep()

def arm_test():
    # global pos

    # while rclpy.ok():
    #     rclpy.spin_once(node, timeout_sec=0)
    current_time = node.get_clock().now().nanoseconds / 1e9 - start_time
    # pos = sine(current_time)
    p_d =np.array([0, 0.33])
    p_d[0] += sine(current_time)
    q = inverse_kinematics(p_d, currentLeftJointState.position[:2])
    # pos = sine(current_time)
    msg = RobotCommand()
    for i in range(8):
        subMsg = MotorCommand()
        subMsg.mode = 0
        subMsg.id = i
        msg.motor_command.append(subMsg)
    # pos = 0.1
    # msg.motor_command[1].tau = pos
    # msg.motor_command[1].q = pos
    msg.motor_command[1].q = q[0]
    msg.motor_command[2].q = q[1]

    pub.publish(msg)
    msg = JointState()
    msg.position = [pos]
    pubCommand.publish(msg)
    # rate.sleep()

INIT_POSE = [0] * 8
POSE1 = [0] * 8
# POSE1[1] = -1.1112
# POSE1[2] = -0.1829
# end:[0.28，0.15]
POSE2 = [0] * 8
POSE2[1] = -0.28798
POSE2[2] = -0.21917
# end:[0]
POSE3 = [0] * 8
POSE3[1] = -0.715585
POSE3[2] = -0.148353
def set_arm_pose():
    pub = node.create_publisher(RobotCommand,'/bimaxArmCommandValues',10)
    rate = node.create_rate(100)  # 50 Hz
    while rclpy.ok():
        rclpy.spin_once(node, timeout_sec=0)
        msg = RobotCommand()
        for i in range(8):
            subMsg = MotorCommand()
            subMsg.mode = 0
            subMsg.id = i
            subMsg.q = POSE3[i]
            msg.motor_command.append(subMsg)
        pub.publish(msg)
        rate.sleep()

if __name__ == '__main__':
    try:
        rclpy.init()
        node = rclpy.create_node('arm_tester')
        node.create_subscription(RobotState, '/bimaxArmStateValues', arm_state_callback, 10)
        pub = node.create_publisher(RobotCommand,'/bimaxArmCommandValues',10)
        pubCommand = node.create_publisher(JointState,'/device/control/arm_test_driver',10)
        rate = node.create_rate(100)  # 50 Hz

        start_time = node.get_clock().now().nanoseconds / 1e9
        amplitude = 0.8
        # 3 秒一个周期
        period = 3

        # speed = 0.6
        # pos_high = 3.14159 / 3 / 2
        # pos_low = -3.14159 / 3 / 2
        pos = 0.0
        # main()
        # arm_test()
        
        node.create_timer(1.0 / 100, arm_effort_test)
        # node.create_timer(1.0 / 100, arm_test)
        # set_arm_pose()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        # node.cleanup()
        rclpy.shutdown()