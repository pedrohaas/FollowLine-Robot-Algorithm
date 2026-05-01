"""
robot.launch.py — Complete line-following robot stack.

Startup order:
  t=0s → v4l2_camera, motors_node       (hardware)
  t=3s → camera_node                    (needs camera driver ready)
  t=5s → linefollow_node, arbiter_node  (needs camera_node publishing)
  t=6s → dashboard_node                 (shows live status in terminal)
"""

from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import TimerAction


def generate_launch_description():

    camera_driver = Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name='v4l2_camera',
        output='log',
        parameters=[{
            'image_size': [320, 240],
            'camera_frame_id': 'camera_optical_frame',
            'time_per_frame': [1, 10],
        }],
    )

    motor_driver = Node(
        package='voiture2a_motors_driver',
        executable='motors_node',
        name='motors_node',
        output='screen',   # temporary: show I2C errors for diagnosis
    )

    camera_node = TimerAction(
        period=3.0,
        actions=[Node(
            package='voiture_localization',
            executable='camera_node',
            name='camera_node',
            output='log',
        )],
    )

    linefollow_node = TimerAction(
        period=5.0,
        actions=[Node(
            package='voiture_arbiter',
            executable='linefollow_node',
            name='linefollow_node',
            output='log',
        )],
    )

    arbiter_node = TimerAction(
        period=5.0,
        actions=[Node(
            package='voiture_arbiter',
            executable='arbiter_node',
            name='arbiter_node',
            output='log',
        )],
    )

    dashboard_node = TimerAction(
        period=6.0,
        actions=[Node(
            package='voiture_arbiter',
            executable='dashboard_node',
            name='dashboard_node',
            output='screen',
        )],
    )

    image_saver_node = TimerAction(
        period=7.0,   # start after camera_node is publishing both topics
        actions=[Node(
            package='voiture_localization',
            executable='image_saver_node',
            name='image_saver_node',
            output='log',
        )],
    )

    return LaunchDescription([
        camera_driver,
        motor_driver,
        camera_node,
        linefollow_node,
        arbiter_node,
        dashboard_node,
        image_saver_node,
    ])
