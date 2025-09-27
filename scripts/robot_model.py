import numpy as np
import math
from typing import Tuple, Optional, Union
from dataclasses import dataclass

import matplotlib.pyplot as plt
from scipy.spatial import ConvexHull
from scipy.spatial.distance import cdist

# 添加必要的导入
try:
    from scipy.spatial import ConvexHull
except ImportError:
    print("警告: scipy未安装，可达空间计算功能将不可用")
    ConvexHull = None


@dataclass
class BimaxParams:
    """Bimax机器人参数配置"""
    # 左臂长度参数 [l0, l1]
    left_arm_length: Tuple[float, float] = (0.239,  0.2963)  # 默认值，需要根据实际机器人调整
    # 关节限制
    joint_limits: Tuple[Tuple[float, float], Tuple[float, float]] = (
        (-3.14, 3.14),  # joint1 限制
        (-3.14, 3.14)   # joint2 限制
    )


class BimaxModel:
    """
    Bimax机器人模型类，提供逆运动学求解功能
    基于inverse_kin.cpp的实现，使用纯numpy实现
    """
    
    def __init__(self, params: Optional[BimaxParams] = None):
        """
        初始化Bimax模型
        
        Args:
            params: 机器人参数配置
        """
        self.params = params if params is not None else BimaxParams()
        
        # 将参数转换为numpy数组
        self.l0 = np.array(self.params.left_arm_length[0])
        self.l1 = np.array(self.params.left_arm_length[1])
        self.l = np.array(self.params.left_arm_length)
        
        # 关节限制
        self.joint_limits = np.array(self.params.joint_limits)
        
    def inverse_kinematics(self, target_pos: Union[np.ndarray, list], 
                          arm_index: int = 0) -> np.ndarray:
        """
        求解逆运动学
        
        Args:
            target_pos: 目标位置 [x, y] 或 [[x, y]] (支持批量输入)
            arm_index: 手臂索引 (0: 左臂, 1: 右臂，目前只支持左臂)
            
        Returns:
            joint_angles: 关节角度 [q1, q2] 或 [[q1, q2]]
        """
        if arm_index != 0:
            raise ValueError("Currently only left arm (arm_index=0) is supported")
        
        # 确保输入是numpy数组
        if isinstance(target_pos, list):
            target_pos = np.array(target_pos)
        
        # 处理批量输入
        if target_pos.ndim == 1:
            target_pos = target_pos.reshape(1, -1)
        
        batch_size = target_pos.shape[0]
        
        # 提取x, y坐标
        x = target_pos[:, 0]
        y = target_pos[:, 1]
        
        # 计算关节角度
        # 基于inverse_kin.cpp的实现
        # q[1] = asin((x^2 + y^2 - l0^2 - l1^2) / (2 * l0 * l1))
        numerator = x**2 + y**2 - self.l0**2 - self.l1**2
        denominator = 2 * self.l0 * self.l1
        q1 = np.arcsin(np.clip(numerator / denominator, -1.0, 1.0))
        
        # 计算q[0] = atan2((y*l1*cos(q1) - x*l0 - x*sin(q1)*l1), (x*cos(q1)*l1 + y*l0 + y*sin(q1)*l1))
        cos_q1 = np.cos(q1)
        sin_q1 = np.sin(q1)
        
        atan2_numerator = y * self.l1 * cos_q1 - x * self.l0 - x * sin_q1 * self.l1
        atan2_denominator = x * cos_q1 * self.l1 + y * self.l0 + y * sin_q1 * self.l1
        
        q0 = np.arctan2(atan2_numerator, atan2_denominator)
        
        # 组合结果
        joint_angles = np.column_stack([q0, q1])
        
        # 应用关节限制
        joint_angles = np.clip(joint_angles, 
                             self.joint_limits[:, 0], 
                             self.joint_limits[:, 1])
        
        # 如果输入是单个位置，返回单个结果
        if batch_size == 1:
            joint_angles = joint_angles.squeeze(0)
            
        return joint_angles
    
    def forward_kinematics(self, joint_angles: Union[np.ndarray, list]) -> np.ndarray:
        """
        正运动学求解
        
        Args:
            joint_angles: 关节角度 [q1, q2] 或 [[q1, q2]]
            
        Returns:
            end_effector_pos: 末端执行器位置 [x, y]
        """
        # 确保输入是numpy数组
        if isinstance(joint_angles, list):
            joint_angles = np.array(joint_angles)
        
        # 处理批量输入
        if joint_angles.ndim == 1:
            joint_angles = joint_angles.reshape(1, -1)
        
        q0 = joint_angles[:, 0]
        q1 = joint_angles[:, 1]
        
        # 计算末端执行器位置 - 基于forward_kin.py的正确实现
        # pos[0] = cos(q[0]) * cos(q[1]) * l[1] - sin(q[0]) * (l[0] + l[1] * sin(q[1]))
        # pos[1] = cos(q[1]) * sin(q[0]) * l[1] + cos(q[0]) * (l[0] + l[1] * sin(q[1]))
        x = np.cos(q0) * np.cos(q1) * self.l1 - np.sin(q0) * (self.l0 + self.l1 * np.sin(q1))
        y = np.cos(q1) * np.sin(q0) * self.l1 + np.cos(q0) * (self.l0 + self.l1 * np.sin(q1))
        
        end_effector_pos = np.column_stack([x, y])
        
        # 如果输入是单个关节角度，返回单个结果
        if joint_angles.shape[0] == 1:
            end_effector_pos = end_effector_pos.squeeze(0)
            
        return end_effector_pos
    
    def check_reachability(self, target_pos: Union[np.ndarray, list]) -> bool:
        """
        检查目标位置是否可达
        
        Args:
            target_pos: 目标位置 [x, y]
            
        Returns:
            reachable: 是否可达
        """
        if isinstance(target_pos, list):
            target_pos = np.array(target_pos)
        
        x, y = target_pos[0], target_pos[1]
        distance = np.sqrt(x**2 + y**2)
        
        # 检查是否在工作空间内
        min_reach = abs(self.l0 - self.l1)
        max_reach = self.l0 + self.l1
        
        return min_reach <= distance <= max_reach
    
    def get_workspace_boundary(self) -> Tuple[float, float]:
        """
        获取工作空间边界
        
        Returns:
            min_reach, max_reach: 最小和最大可达距离
        """
        min_reach = abs(self.l0 - self.l1)
        max_reach = self.l0 + self.l1
        return float(min_reach), float(max_reach)
    
    def calculate_reachable_space(self):
        """
        计算机械臂的可达空间点云和轮廓点
        
        Returns:
            tuple: (reachable_space_point_cloud, reachable_space_contour_points)
                - reachable_space_point_cloud: 可达空间点云，形状为(N, 2)
                - reachable_space_contour_points: 轮廓点，形状为(M, 2)
        """
        
        # 1 step: 计算点云区域
        # 关节角度范围（单位：度）
        q1_range = np.arange(-100, 70, 1)  # 关节1范围
        q2_range = np.arange(-70, 70, 1)   # 关节2范围
        
        # 将角度转换为弧度
        q1_rad = np.deg2rad(q1_range)
        q2_rad = np.deg2rad(q2_range)
        
        # 生成关节角度组合的矩阵
        q1_mesh, q2_mesh = np.meshgrid(q1_rad, q2_rad)
        
        # 正向运动学计算末端执行器的位置
        # 基于ee_reachable_space_v2.py中的公式
        l0 = self.l0
        l1 = self.l1
        
        x = (np.cos(q1_mesh) * np.cos(q2_mesh) * l1 - 
             np.sin(q1_mesh) * (l0 + l1 * np.sin(q2_mesh)))
        y = (np.cos(q1_mesh) * (l0 + l1 * np.sin(q2_mesh)) + 
             np.cos(q2_mesh) * l1 * np.sin(q1_mesh))
        
        # 将结果展平为一维数组
        x_flat = x.flatten()
        y_flat = y.flatten()
        
        # 组合成点云
        point_cloud = np.column_stack([x_flat, y_flat])
        
        # 2 step：将点云中x值小于0.1的点滤除
        valid_mask = point_cloud[:, 0] >= 0.11
        filtered_point_cloud = point_cloud[valid_mask]
        
        # 3 step：求点云的轮廓点
        if len(filtered_point_cloud) < 3:
            print("警告: 过滤后点云数量不足，无法计算轮廓")
            return filtered_point_cloud, np.array([])
        
        # 使用凸包算法计算轮廓点
        if ConvexHull is None:
            print("警告: scipy未安装，无法计算轮廓点")
            return filtered_point_cloud, np.array([])
        
        try:
            hull = ConvexHull(filtered_point_cloud)
            contour_points = filtered_point_cloud[hull.vertices]
            
            # 对轮廓点进行排序，确保它们是连续的
            # 计算质心
            centroid = np.mean(contour_points, axis=0)
            
            # 计算每个点相对于质心的角度
            angles = np.arctan2(contour_points[:, 1] - centroid[1], 
                               contour_points[:, 0] - centroid[0])
            
            # 按角度排序
            sorted_indices = np.argsort(angles)
            sorted_contour_points = contour_points[sorted_indices]
            
            # 添加第一个点到末尾，形成闭合轮廓
            closed_contour = np.vstack([sorted_contour_points, sorted_contour_points[0]])
            
            print(f"可达空间计算完成:")
            print(f"  原始点云数量: {len(point_cloud)}")
            print(f"  过滤后点云数量: {len(filtered_point_cloud)}")
            print(f"  轮廓点数量: {len(sorted_contour_points)}")
            
            # 可视化（可选）
            self._visualize_reachable_space(filtered_point_cloud, sorted_contour_points)
            
            return filtered_point_cloud, sorted_contour_points
            
        except Exception as e:
            print(f"计算轮廓点时出错: {e}")
            # 如果凸包计算失败，返回原始点云
            return filtered_point_cloud, np.array([])
    
    def _visualize_reachable_space(self, point_cloud, contour_points):
        """
        保存可达空间可视化图片（不显示，只保存PNG）
        
        Args:
            point_cloud: 点云数据
            contour_points: 轮廓点数据
        """
        try:
            # 设置matplotlib后端为非交互式，避免显示窗口
            import matplotlib
            matplotlib.use('Agg')
            
            plt.figure(figsize=(10, 8))
            
            # 绘制点云
            plt.scatter(point_cloud[:, 0], point_cloud[:, 1], 
                       s=1, color='gray', alpha=0.5, label='Reachable Space')
            
            # 绘制轮廓
            if len(contour_points) > 0:
                # 闭合轮廓
                closed_contour = np.vstack([contour_points, contour_points[0]])
                plt.plot(closed_contour[:, 0], closed_contour[:, 1], 
                        'r-', linewidth=2, label='Contour')
            
            # 添加机器人基座表示
            body_width = 0.352
            body_length = 0.4
            center_x = -0.134  # 根据HIP2BASE调整
            center_y = -0.122
            
            from matplotlib.patches import Rectangle
            body_x = center_x - body_width / 2
            body_y = center_y - body_length / 2
            body = Rectangle((body_x, body_y), body_width, body_length, 
                           linewidth=1, edgecolor='r', facecolor='none')
            plt.gca().add_patch(body)
            
            plt.xlabel('X (m)')
            plt.ylabel('Y (m)')
            plt.title('Bimax Robot Reachable Space')
            plt.axis('equal')
            plt.legend()
            plt.grid(True, alpha=0.3)
            
            # 保存图像（不显示）
            import os
            os.makedirs('reachable_space_visualization', exist_ok=True)
            plt.savefig('reachable_space_visualization/reachable_space.png', dpi=300, bbox_inches='tight')
            plt.close()
            
            print("可达空间可视化已保存到: reachable_space_visualization/reachable_space.png")
            
        except Exception as e:
            print(f"保存可达空间可视化时出错: {e}") 
    
    def solve_ik_with_constraints(self, target_pos: Union[np.ndarray, list],
                                current_joints: Optional[Union[np.ndarray, list]] = None,
                                max_iterations: int = 100,
                                tolerance: float = 1e-6) -> Tuple[np.ndarray, bool]:
        """
        带约束的逆运动学求解（使用数值方法）
        
        Args:
            target_pos: 目标位置 [x, y]
            current_joints: 当前关节角度（用于避免大跳跃）
            max_iterations: 最大迭代次数
            tolerance: 收敛容差
            
        Returns:
            joint_angles: 求解的关节角度
            success: 是否成功求解
        """
        if isinstance(target_pos, list):
            target_pos = np.array(target_pos)
        
        if current_joints is not None and isinstance(current_joints, list):
            current_joints = np.array(current_joints)
        
        # 检查可达性
        if not self.check_reachability(target_pos):
            return np.zeros(2), False
        
        # 使用解析解作为初始值
        initial_guess = self.inverse_kinematics(target_pos)
        
        if current_joints is not None:
            # 选择更接近当前关节的解
            alt_solution = np.array([initial_guess[0] + math.pi, -initial_guess[1]])
            
            dist_current = np.linalg.norm(initial_guess - current_joints)
            dist_alt = np.linalg.norm(alt_solution - current_joints)
            
            if dist_alt < dist_current:
                initial_guess = alt_solution
        
        # 应用关节限制
        joint_angles = np.clip(initial_guess, 
                             self.joint_limits[:, 0], 
                             self.joint_limits[:, 1])
        
        return joint_angles, True


# 便捷函数
def create_bimax_model(arm_lengths: Tuple[float, float] = (0.3, 0.3)) -> BimaxModel:
    """
    创建Bimax模型实例的便捷函数
    
    Args:
        arm_lengths: 手臂长度 [l0, l1]
        
    Returns:
        BimaxModel实例
    """
    params = BimaxParams(left_arm_length=arm_lengths)
    return BimaxModel(params)


# 使用示例
if __name__ == "__main__":
    # 创建模型实例
    model = create_bimax_model(arm_lengths=(0.3, 0.3))
    
    # 测试逆运动学
    target_pos = np.array([0.4, 0.2])
    joint_angles = model.inverse_kinematics(target_pos)
    print(f"Target position: {target_pos}")
    print(f"Joint angles: {joint_angles}")
    
    # 验证正运动学
    end_pos = model.forward_kinematics(joint_angles)
    print(f"End effector position: {end_pos}")
    print(f"Error: {np.linalg.norm(target_pos - end_pos)}")
    
    # 检查可达性
    reachable = model.check_reachability(target_pos)
    print(f"Reachable: {reachable}")
    
    # 获取工作空间边界
    min_reach, max_reach = model.get_workspace_boundary()
    print(f"Workspace: {min_reach:.3f} to {max_reach:.3f}") 

