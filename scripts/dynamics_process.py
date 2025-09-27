#!/usr/bin/env python3
# coding=utf-8
import sys
import time
try:
    sys.path.append("/opt/openrobots/lib/python3.8/site-packages")
finally:
    pass
import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory
from sensor_msgs.msg import JointState
from bimax_msgs.msg import RobotState, MotorState, RobotCommand, MotorCommand
import pinocchio as pin
import numpy as np
# from filterpy.kalman import KalmanFilter
from hrobot_motor_driver.srv import NormalCommand
import os

RATED_TORQUE_0 = 14
RATED_TORQUE_1 = 6.8
STARTING_TORQUE_0 = RATED_TORQUE_0 * 0.12
STARTING_TORQUE_1 = RATED_TORQUE_1 * 0.12
USE_SIMPLE_MODLE = True  # 是否使用简化模型
L0 = 0.274
L1 = 0.231
# L1 = 0.158
######

######
def calc_jacob(q):
    J = np.zeros((2, 2))
    J[0, 0] = -np.sin(q[0]) * np.cos(q[1]) * L1 - np.cos(q[0]) * (L0 + L1 * np.sin(q[1]))
    J[0, 1] = -np.cos(q[0]) * np.sin(q[1]) * L1 - np.sin(q[0]) * np.cos(q[1]) * L1
    J[1, 0] =  np.cos(q[0]) * np.cos(q[1]) * L1 - np.sin(q[0]) * (L0 + L1 * np.sin(q[1]))
    J[1, 1] = -np.sin(q[0]) * np.sin(q[1]) * L1 + np.cos(q[0]) * np.cos(q[1]) * L1

    return J

def forward_kinematics(q):
    x = L0 * (-np.sin(q[0])) + L1 * np.sin(np.pi / 2 - q[0] - q[1])
    y = L0 * np.cos(q[0]) + L1 * np.cos(np.pi / 2 - q[0] - q[1])
    return np.array([x, y])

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

class DynamicsProcessNode(Node):
    def __init__(self):
        super().__init__('dynamics_process_node')
        self.model = None
        self.currentLeftJointState = JointState()
        self.currentRightJointState = JointState()

        self.currentLeftJointAcc = None
        self.currentRightJointAcc = None
        # self.kfLeft = KalmanFilter(dim_x=6, dim_z=6)
        # self.kfLeft.F = np.eye(6)  # 状态转移矩阵（假设匀速运动）
        # self.kfLeft.H = np.eye(6)  # 观测矩阵
        # self.kfLeft.P *= 1000.  # 初始误差协方差
        # self.kfLeft.R = 0.1  # 观测噪声
        # self.kfLeft.Q = 0.1  # 过程噪声
        # self.kfRight = KalmanFilter(dim_x=6, dim_z=6)
        # self.kfRight.F = np.eye(6)
        # self.kfRight.H = np.eye(6)
        # self.kfRight.P *= 1000. 
        # self.kfRight.R = 0.1
        # self.kfRight.Q = 0.1

        self.currentLeftJointState.position = np.zeros(3).tolist()
        self.currentRightJointState.position = np.zeros(3).tolist()

        self.currentLeftJointState.velocity = np.zeros(3).tolist()
        self.currentRightJointState.velocity = np.zeros(3).tolist()

        self.currentLeftJointState.effort = np.zeros(3).tolist()
        self.currentRightJointState.effort = np.zeros(3).tolist()

        self.start_time = self.get_clock().now().nanoseconds / 1e9
        self.lastVelocityLeft = None
        self.lastVelocityRight = None

        self.pose_ee_left = None
        self.pose_ee_right = None
        self.pose_floating = None

        self.msgDt = 1.0 / 100
        self.armJointNames = [
            'left_arm_joint1', 'left_arm_joint2', 'left_arm_joint3',
            'right_arm_joint1', 'right_arm_joint2', 'right_arm_joint3',
        ]
        self.endLinkNames = [
            'left_arm_link4', 'right_arm_link3'
        ]
        
        try:
            # 从参数服务器获取 robot_description
            # self.declare_parameter('robot_description', '')
            # robot_description = self.get_parameter('robot_description').value
            # self.model = pin.buildModelFromXML(robot_description)
            # 从文件获取 robot_description
            self.model = pin.buildModelFromUrdf(os.path.join(get_package_share_directory('bimax_description'), "urdf", "bimax.urdf"))
            self.data = self.model.createData()
            self.q = np.zeros(self.model.nq)
            self.v = np.zeros(self.model.nv)
            self.a = np.zeros(self.model.nv)
            self.t = np.zeros(self.model.nv)
        except Exception as e:
            self.get_logger().error("Failed to get /robot_description: %s", str(e))

        self.create_subscription(RobotState, '/bimaxArmStateValues', self.arm_state_callback, 10)
        self.pub = self.create_publisher(RobotCommand,'/bimaxArmCommandValues',10)
        self.pubCommand = self.create_publisher(JointState,'/device/control/arm_test_driver',10)
        self.pubNormalState = self.create_publisher(JointState,'/joint_states',10)

        # 力位混合配置位置控制轴
        self.S = np.diag([0, 1, 0, 0, 0, 0])
        # 控制参数
        Kp_pos = np.diag([1000, 100, 60])
        Kp_ori = np.diag([10, 10, 10])
        Kd_pos = np.diag([70, 25, 20])
        Kd_ori = np.diag([5, 5, 5])

        Kf_pos = np.diag([1, 1, 1])
        Kf_ori = np.diag([0.2, 0.2, 0.5])

        self.endImpedanceKp = np.block([[Kp_pos, np.zeros((3, 3))], [np.zeros((3, 3)), Kp_ori]])
        self.endImpedanceKd = np.block([[Kd_pos, np.zeros((3, 3))], [np.zeros((3, 3)), Kd_ori]])
        self.endImpedanceKf = np.block([[Kf_pos, np.zeros((3, 3))], [np.zeros((3, 3)), Kf_ori]])
        # self.timer = rospy.Timer(rospy.Duration(1), self.im_timer_callback)

        # 波发生器周期
        self.period = 3
        # 波发生器振幅
        self.amplitude = 0.18

        self.get_logger().info("Dynamics process node started.")

    def test(self):
        return
    
    def sine_wave(self, t):
        omega = 2 * np.pi / self.period
        return self.amplitude * np.sin(omega * t)
    
    def calulate_force_position_hybrid_torque(self, side='left', type='normal'):
        if type == 'normal':
            if side == 'left':
                effectorID = self.model.getFrameId(self.endLinkNames[0])
            elif side == 'right':
                effectorID = self.model.getFrameId(self.endLinkNames[1])
            p = self.data.oMf[effectorID] # 当前末端位姿
            if side == 'left':
                # 零位时的末端(link3)
                # p_d = np.array([0.347, 0.418, 0.017, 0, 0, 0])
                # 零位时的末端(link4)
                # p_d = np.array([0.399, 0.418, -0.028, 0, 0, 0])
                p_d = pin.SE3(np.eye(3), np.array([0.347, 0.418, -0.028]))
                p_d.translation[0] = 0.55
                # 调整y轴目标期望到中间位置
                p_d.translation[1] = 0.15
            elif side == 'right':
                # 零位时的末端
                # p_d = np.array([0.325, -0.376, 0.017, 0, 0, 0])
                p_d = pin.SE3(np.eye(3), np.array([0.325, -0.376, 0.017]))
                p_d.translation[0] = 0.463
                p_d.translation[1] = -0.15
            J = pin.computeFrameJacobian(self.model, self.data, self.q, effectorID, pin.LOCAL_WORLD_ALIGNED)
            # 设置y轴期望位置为正弦波
            t = self.get_clock().now().nanoseconds / 1e9 - self.start_time
            p_d.translation[1] += self.amplitude * np.sin(2 * np.pi / self.period * t)
            # # 计算误差李代数
            # e_p = pin.log(p_d.inverse() * p).vector
            e_p = np.concatenate((p_d.translation - p.translation, np.zeros(3)))  # 只考虑位置误差
            p_dot_d = np.array([0, self.amplitude * 2 * np.pi / self.period * np.cos(2 * np.pi / self.period * t), 0, 0, 0, 0])
            p_dot = np.dot(J, self.v)
            e_p_dot = p_dot_d - p_dot  # 计算速度误差
            u_p = np.dot(self.endImpedanceKp, e_p) + np.dot(self.endImpedanceKd, e_p_dot)

            f = np.dot(np.linalg.pinv(J.T), self.t)  # 力传感器测量值转换到关节空间
            # 期望X轴力为5N，其余为0
            f_d = np.array([6, 0, 0, 0, 0, 0])  
            e_f = f_d - f

            if side == 'left':
                J_sub = J[:, [3 ,4]]
            elif side == 'right':
                J_sub = J[:, [11, 12]]
            # tau = np.dot(J.T, np.dot(self.S, np.dot(self.endImpedanceKp, e_p)) + np.dot((np.eye(6) - self.S), np.dot(self.endImpedanceKf, e_f)))
            # tau = np.dot(J.T, np.dot(np.diag([0, 1, 0, 0, 0, 0]), np.dot(self.endImpedanceKp, e_p)))
            # tau = np.dot(J.T, np.dot(np.diag([0, 1, 0, 0, 0, 0]), u_p) + np.dot(np.diag([1, 0, 0, 0, 0, 0]), np.dot(self.endImpedanceKf, e_f)))
            # tau = np.dot(J.T, np.dot(np.diag([1, 1, 0, 0, 0, 0]), u_p))
            tau = np.dot(J_sub.T, np.dot(np.diag([0, 1, 0, 0, 0, 0]), u_p) + np.dot(np.diag([1, 0, 0, 0, 0, 0]), np.dot(self.endImpedanceKf, e_f)))
        else:
            q = self.currentLeftJointState.position[:2]
            v = self.currentLeftJointState.velocity[:2]
            t = self.currentLeftJointState.effort[:2]
            J = calc_jacob(q)

            # 3. 位置控制：在y方向控制位置（转为关节空间的速度/力矩）
            # 当前末端 y 位置
            p = forward_kinematics(q)
            p_d =np.array([0.33, 0.03])
            t_diff = self.get_clock().now().nanoseconds / 1e9 - self.start_time
            p_d[1] += self.amplitude * np.sin(2 * np.pi / self.period * t_diff)
            e_p = p_d - p  # 位置误差
            p_dot_d = np.array([0, self.amplitude * 2 * np.pi / self.period * np.cos(2 * np.pi / self.period * t_diff)])
            p_dot = np.dot(J, v)
            e_p_dot = p_dot_d - p_dot  # 计算速度误差
            u_p = np.dot(self.endImpedanceKp[:2,:2], e_p) + np.dot(self.endImpedanceKd[:2,:2], e_p_dot)
            # u_p = np.dot(self.endImpedanceKp[:2,:2], e_p)

            f_d = np.array([4, 0.0])

            # tau = np.dot(J.T, np.dot(np.diag([1, 1]), u_p))
            # 开环控制
            tau = np.dot(J.T, np.dot(np.diag([0, 1]), u_p) + np.dot(np.diag([1, 0]), f_d))

            # f = np.dot(np.linalg.pinv(J.T), t)  # 力传感器测量值转换到关节空间
            # e_f = f_d - f  # 力误差
            # tau = np.dot(J.T, np.dot(np.diag([0, 1]), u_p) + np.dot(np.diag([1, 0]), np.dot(self.endImpedanceKf[:2,:2], e_f)))
        return tau

    def compute_force_position_hybrid_control(self, type='normal'):
        msg = RobotCommand()
        if type == 'normal':
            pin.forwardKinematics(self.model, self.data, self.q, self.v)
            pin.updateFramePlacements(self.model, self.data)
            tauLeft = self.calulate_force_position_hybrid_torque('left')
            # tauRight = self.calulate_force_position_hybrid_torque('right')
            # result = tauLeft + tauRight
            result = tauLeft
            # for i, joint_name in enumerate(self.armJointNames):
            #     joint_id = self.model.joints[self.model.getJointId(joint_name)].idx_v
            #     t_ff[i] = result[joint_id]
            #     print("joint_name: {}, result: {}".format(joint_name, result[joint_id]))
            # for i, joint_name in enumerate(self.armJointNames[:3]):
            #     joint_id = self.model.joints[self.model.getJointId(joint_name)].idx_v
            #     t_ff[i] = result[joint_id]
            #     # print("joint_name: {}, result: {}".format(joint_name, result[joint_id]))
        else:
            tauLeft = self.calulate_force_position_hybrid_torque('left', type)
            result = tauLeft
        t_ff = np.zeros(6)
        t_ff[0] = result[0]
        t_ff[1] = result[1]
        indexMapping = {1:0, 2:1, 3:2, 5:3 , 6:4, 7:5}
        for i in range(8):
            subMsg = MotorCommand()
            subMsg.mode = 2
            subMsg.id = i
            if i in indexMapping:
                subMsg.tau = t_ff[indexMapping[i]]
            else:
                subMsg.tau = 0
            msg.motor_command.append(subMsg)
        self.pub.publish(msg)
        msg = JointState()
        msg.header.stamp = self.get_clock().now()
        msg.name = ['left_lift_joint', 'left_arm_joint1', 'left_arm_joint2', 'left_arm_joint3',
                    'right_lift_joint','right_arm_joint1', 'right_arm_joint2', 'right_arm_joint3']
        msg.position = [0] + self.currentLeftJointState.position + [0] + self.currentRightJointState.position
        msg.effort = t_ff.tolist()
        msg.effort.insert(0,0)
        msg.effort.insert(4,0)
        self.pubNormalState.publish(msg)

    def test_control(self):
        msg = RobotCommand()

    def arm_state_callback(self, msg):
        try:
            assert msg.motor_num == 8, "Motor number must be 8"
            # 转化msg.motor_state到JointState
            for i in range(2):
                self.currentLeftJointState.position[i] = msg.motor_state[i+1].q if not np.isnan(msg.motor_state[i+1].q) else 0.0
                self.currentLeftJointState.velocity[i] = msg.motor_state[i+1].dq if not np.isnan(msg.motor_state[i+1].dq) else 0.0
                self.currentLeftJointState.effort[i] = msg.motor_state[i+1].tau if not np.isnan(msg.motor_state[i+1].tau) else 0.0
                self.currentRightJointState.position[i] = msg.motor_state[i+4].q if not np.isnan(msg.motor_state[i+4].q) else 0.0
                self.currentRightJointState.velocity[i] = msg.motor_state[i+4].dq if not np.isnan(msg.motor_state[i+4].dq) else 0.0
                self.currentRightJointState.effort[i] = msg.motor_state[i+4].tau if not np.isnan(msg.motor_state[i+4].tau) else 0.0

                # # 如果是第一次接收到位置，初始化
                # if self.lastVelocityLeft is None:
                #     self.currentLeftJointAcc = np.zeros(6)
                # else:
                #     # 计算速度的估算值，左右手拼接为一个
                #     currentVelocity = np.concatenate(np.array(self.currentLeftJointState.velocity), np.array(self.currentRightJointState.velocity))
                #     accelerationEstimateLeft = (currentVelocity - self.lastVelocityLeft) / self.msgDt

                #     # 使用卡尔曼滤波器对速度进行估算
                #     self.kfLeft.predict()
                #     self.kfLeft.update(accelerationEstimateLeft)
                #     accelerationEstimateLeft = self.kfLeft.x
                #     self.currentLeftJointAcc = accelerationEstimateLeft
                # self.lastVelocityLeft = currentVelocity
        except Exception as e:
            self.get_logger().error("Error in arm_state_callback: %s", str(e))
        
    def update_param(self):
        # 读取 joint positions
        for i in range(3):
            jointNameLeft = self.armJointNames[i]
            jointNameRight = self.armJointNames[i+3]
            indexLeftQ = self.model.joints[self.model.getJointId(jointNameLeft)].idx_q
            indexRightQ = self.model.joints[self.model.getJointId(jointNameRight)].idx_q
            indexLeftV = self.model.joints[self.model.getJointId(jointNameLeft)].idx_v
            indexRightV = self.model.joints[self.model.getJointId(jointNameRight)].idx_v

            self.q[indexLeftQ] = self.currentLeftJointState.position[i]
            self.q[indexRightQ] = self.currentRightJointState.position[i]
            self.v[indexLeftV] = self.currentLeftJointState.velocity[i]
            self.v[indexRightV] = self.currentRightJointState.velocity[i]
            # print("jointNameLeft: {}, LeftV: {}".format(jointNameLeft, self.currentLeftJointState.velocity[i]))
            # print("jointNameRight: {}, RightV: {}".format(jointNameRight, self.currentRightJointState.velocity[i]))
            # self.v[indexLeftV] = 0
            # self.v[indexRightV] = 0
            self.t[indexLeftV] = self.currentLeftJointState.effort[i]
            self.t[indexRightV] = self.currentRightJointState.effort[i]

    def ec_timer_callback(self, event):
        if USE_SIMPLE_MODLE:
            self.compute_force_position_hybrid_control(type='simple')
            return
        if self.model is None:
            return
        self.update_param()
        self.compute_force_position_hybrid_control()

        # self.test()

    def ci_timer_callback(self):
        idealQ0 = np.pi/2
        # idealQ0 = 0
        idealQ1 = -np.pi/2
        outputMaxTorque0 = 3
        outputMaxTorque1 = 1.5
        q0 = self.currentLeftJointState.position[0]
        q1 = self.currentLeftJointState.position[1]
        t0 = self.currentLeftJointState.effort[0]
        t1 = self.currentLeftJointState.effort[1]
        v0 = self.currentLeftJointState.velocity[0]
        v1 = self.currentLeftJointState.velocity[1]
        e0 = idealQ0 - q0
        e1 = idealQ1 - q1
        msg = RobotCommand()
        currntTime = self.get_clock().now().nanoseconds / 1e9
        # 停发指令一定时间
        if self.modeState == 2:
            if currntTime - self.startTime > 1:
                self.modeState = 3
            return
        # 开始碰撞后回位
        elif self.modeState == 3:
            for i in range(8):
                subMsg = MotorCommand()
                subMsg.mode = 0
                subMsg.id = i
                msg.motor_command.append(subMsg)
            msg.motor_command[1].q = self.targetQ0
            msg.motor_command[2].q = self.targetQ1
            if abs(q0 - self.targetQ0) < 0.01 and abs(q1 - self.targetQ1) < 0.01:
                self.modeState = 4
        else:
            for i in range(8):
                subMsg = MotorCommand()
                subMsg.mode = 2
                subMsg.id = i
                msg.motor_command.append(subMsg)
            if abs(e0) <= 0.01 and abs(e1) <= 0.01:
                self.modeState = 0
                self.timer.cancel()
                self.get_logger().info("Change to initial posture process stopped.")
            if self.modeState == 1:
                self.targetQ0 = q0
                self.targetQ1 = q1
                if abs(e0) > 0.01:
                    torqueCmd = outputMaxTorque0 * np.tanh(10 * e0)
                    # 小角度不考虑碰撞
                    if abs(torqueCmd) < STARTING_TORQUE_0:
                        tau0 = STARTING_TORQUE_0 * np.sign(e0)
                    else:
                        if abs(t0) > outputMaxTorque0 * 0.95 and abs(v0) < 0.2:
                            self.targetQ0 = q0 - np.sign(e0) * np.deg2rad(10)
                            # 当力矩初算较大时才成立（符合上层if条件）
                            if (np.sign(e0) * self.targetQ0) < (np.sign(e0) * self.originQ0):
                                self.targetQ0 = self.originQ0
                            self.modeState = 2
                        else:
                            tau0 = torqueCmd
                else:
                    tau0 = 0
                if abs(e1) > 0.01:
                    torqueCmd = outputMaxTorque1 * np.tanh(10 * e1)
                    # 小角度不考虑碰撞
                    if abs(torqueCmd) < STARTING_TORQUE_1:
                        tau1 = STARTING_TORQUE_1 * np.sign(e1)
                    else:
                        if abs(t1) > outputMaxTorque1 * 0.95 and abs(v1) < 0.2:
                            self.targetQ1 = q1 - np.sign(e1) * np.deg2rad(10)
                            # 当力矩初算较大时才成立（符合上层if条件）
                            if (np.sign(e1) * self.targetQ1) < (np.sign(e1) * self.originQ1):
                                self.targetQ1 = self.originQ1
                            self.modeState = 2
                        else:
                            tau1 = torqueCmd
                else:
                    tau1 = 0
                if self.modeState == 2:
                    self.startTime = currntTime
                    tau0 = 0
                    tau1 = 0
                msg.motor_command[1].tau = float(tau0)
                msg.motor_command[2].tau = float(tau1)
            # 等待力矩写0完成
            elif self.modeState == 4:
                if abs(t0) < 0.001 and abs(t1) < 0.001:
                    self.modeState = 0
                    self.timer.cancel()
                    self.get_logger().info("Finish modeState 3.")
        self.pub.publish(msg)

    def test_timer_callback(self, event):
        self.test_control()

    def set_command(self, command):
        # 沿边清扫模式
        if command == "ec_mode":
            self.start_time = self.get_clock().now().nanoseconds / 1e9
            self.timer = self.create_timer(self.msgDt, self.ec_timer_callback)
            self.get_logger().info("Edge cleaning process started.")
        # 手臂回仓模式
        elif command == "ci_mode":
            self.start_time = self.get_clock().now().nanoseconds / 1e9
            self.originQ0 =  self.currentLeftJointState.position[0]
            self.originQ1 = self.currentLeftJointState.position[1]
            self.modeState = 1
            self.timer = self.create_timer(self.msgDt, self.ci_timer_callback)
            self.get_logger().info("Change to initial posture process started.")
        elif command == "stop":
            if self.timer:
                self.timer.cancel()
                self.timer = None
            self.get_logger().info("Dynamics process stopped.")
        elif command == "test":
            self.start_time = self.get_clock().now().nanoseconds / 1e9
            self.timer = self.create_timer(self.msgDt, self.test_timer_callback)
            self.get_logger().info("Test process started.")
        else:
            self.get_logger().error("Invalid command: %s", command)

class CommunicationServer:
    def __init__(self, sm):
        self.sm = sm
        self.sm.create_service(NormalCommand, '/dynamics_process/command', self.command_ctr_callback)

    def command_ctr_callback(self, req, res):
        if req.idx == 1:
            self.sm.set_command("ec_mode")
        elif req.idx == 2:
            self.sm.set_command("ci_mode")
        elif req.idx == 0:
            self.sm.set_command("stop")
        elif req.idx == 9:
            self.sm.set_command("test")
        elif req.idx == -1:
            self.sm.stop()
        else:
            res.result = "Invalid input"
            return res
        res.result = "Succeed"
        return res
    
if __name__ == "__main__":
    rclpy.init()
    try:
        node = DynamicsProcessNode()
        communicationServer = CommunicationServer(node)
        # 自动执行防止数据未收到
        time.sleep(0.5)
        node.set_command("ci_mode")
        # node.set_command("test")
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()