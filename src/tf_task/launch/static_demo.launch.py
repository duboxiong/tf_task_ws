"""第 1 题 + 第 3 题：一条命令同时起静态广播器和监听器。

    ros2 launch tf_task static_demo.launch.py
    ros2 launch tf_task static_demo.launch.py tilt_deg:=0.0      # 不倾斜
    ros2 launch tf_task static_demo.launch.py x:=0.20 z:=0.50    # 换安装尺寸

监听器默认查 base_link <- laser，和广播器发的边一致，所以一启动就能看到
translation 0.35 0.00 0.18 / rotation 0.00 0.09 0.00 1.00。
"""

import math

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def _deg2rad(deg_substitution):
    """launch 参数在运行时才是字符串，所以角度换算要写成表达式，不能在这里直接算。"""
    return PythonExpression(
        ['float("', deg_substitution, '") * ', str(math.pi), ' / 180.0'])


def generate_launch_description():
    # 安装尺寸做成 launch 参数，演示时不用改代码
    x = LaunchConfiguration('x')
    y = LaunchConfiguration('y')
    z = LaunchConfiguration('z')
    tilt_deg = LaunchConfiguration('tilt_deg')

    decl_args = [
        DeclareLaunchArgument('x', default_value='0.35', description='雷达相对底盘中心前伸（m）'),
        DeclareLaunchArgument('y', default_value='0.00', description='左右偏移（m）'),
        DeclareLaunchArgument('z', default_value='0.18', description='安装高度（m）'),
        DeclareLaunchArgument('tilt_deg', default_value='10.0', description='向下俯仰角（度）'),
    ]

    static_tf = Node(
        package='tf_task',
        executable='static_tf_broadcaster',
        name='static_tf_broadcaster',
        output='screen',
        parameters=[{
            'x': x,
            'y': y,
            'z': z,
            'roll': 0.0,
            # 度 -> 弧度：10° = 0.174533 rad，对应作业里的 q.setRPY(0, 0.1745, 0)
            'pitch': _deg2rad(tilt_deg),
            'yaw': 0.0,
            'parent_frame': 'base_link',
            'child_frame': 'laser',
        }],
    )

    listener = Node(
        package='tf_task',
        executable='tf_listener',
        name='tf_listener',
        output='screen',
        parameters=[{
            'target_frame': 'base_link',   # 参考系
            'source_frame': 'laser',       # 被表达的系
        }],
    )

    return LaunchDescription(decl_args + [static_tf, listener])
