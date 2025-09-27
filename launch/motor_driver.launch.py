from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import DeclareLaunchArgument
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution

def generate_launch_description():
    hrobot_config = PathJoinSubstitution([
        FindPackageShare("my_motor_driver"), "config", "motors.yaml"
    ])

    return LaunchDescription([
        # # robot_state_publisher 节点
        # Node(
        #     package="robot_state_publisher",
        #     executable="robot_state_publisher",
        #     name="robot_state_publisher",
        #     parameters=[{"robot_description": urdf_file}]
        # ),

        # # rviz 可视化
        # Node(
        #     package="rviz2",
        #     executable="rviz2",
        #     name="rviz",
        #     arguments=["-d", rviz_config],
        #     output="screen"
        # ),

        # 电机驱动主节点
        Node(
            package="my_motor_driver",
            executable="my_motor_driver_node",
            name="my_motor_driver",
            output="screen",
            parameters=[hrobot_config]
        ),

        # #可选节点（注释中）
        Node(
            package="my_motor_driver",
            executable="dix_lifter_driver.py",
            name="dix_lifter_driver",
            output="screen"
        ),
        # Node(
        #     package="hrobot_motor_driver",
        #     executable="left_hand_driver.py",
        #     name="left_hand_driver",
        #     output="screen"
        # ),
                #升降机构驱动节点
        # Node(
        #     package="hrobot_motor_driver",
        #     executable="gripper_driver.py",
        #     name="gripper",
        #     output="screen"
        # ),
        #升降机构驱动节点
        # Node(
        #     package="hrobot_motor_driver",
        #     executable="running.py",
        #     name="running",
        #     output="screen"
        # ),
    ])
