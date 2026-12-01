"""第 2 题：一条命令起 turtlesim + 动态广播器。

    ros2 launch tf_task turtle_demo.launch.py

然后再开一个终端用小键盘控制小乌龟（teleop 需要独占终端读按键，
所以不方便放进 launch）：

    ros2 run turtlesim turtle_teleop_key

观察动态 TF：

    ros2 run tf2_ros tf2_echo world turtle1
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    parent_frame = LaunchConfiguration('parent_frame')
    child_frame = LaunchConfiguration('child_frame')

    decl_args = [
        DeclareLaunchArgument('parent_frame', default_value='world', description='父坐标系'),
        DeclareLaunchArgument('child_frame', default_value='turtle1', description='子坐标系'),
    ]

    turtlesim = Node(
        package='turtlesim',
        executable='turtlesim_node',
        name='turtlesim',
        output='screen',
    )

    dynamic_tf = Node(
        package='tf_task',
        executable='dynamic_tf_broadcaster',
        name='dynamic_tf_broadcaster',
        output='screen',
        parameters=[{
            'parent_frame': parent_frame,
            'child_frame': child_frame,
        }],
    )

    return LaunchDescription(decl_args + [turtlesim, dynamic_tf])
