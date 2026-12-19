# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only

"""
Example: run a single stepper driver node for one wheel.

The robot launch files in cmeresearch_bringup start one of these per wheel.
"""
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package='cmeresearch_stepper_driver',
            namespace='tf_drivers',
            executable='stepper_driver_node',
            name='cmeresearch_stepper_driver',
            remappings=[
                ('drive_input', '/cmexa_base/front_right/cmd_vel'),
                ('drive_output', '/cmexa_base/front_right/feedback'),
            ],
            parameters=[{
                'bricklet_host': 'localhost',  # brickd on this host
                'bricklet_port': 4223,
                'brick_position': 'a',
                'step_resolution': 8,  # microsteps: 1, 2, 4, ..., 256
                'interpolation': True,
                'acceleration': 5000,
                'deceleration': 5000,
                'steps_per_revolution': 200,
                'gear_ratio': 1.0,
                'mirror_direction': False,
                'max_step_vel': 5000,
                'wheel_name': 'front_right',
                'hw_simulation': False,
                'command_timeout': 0.5,   # stop if commands stop arriving [s]
                'feedback_timeout': 0.5,  # bricklet data older than this = lost [s]
                # Full brake if /robot_state is silent this long [s]; 0 to test
                # without the state machine (sm_robot) running.
                'state_timeout': 1.0,
                'feedback_rate': 50.0,  # drive_output [Hz]
                'connect_retry_ms': 1000,  # retry while brickd is not up yet
                'standstill_current': 200,
                'motor_run_current': 800,
                'standstill_delay_time': 300,
                'power_down_time': 1000,
                'stealth_threshold': 450,
                'coolstep_threshold': 500,
                'classic_threshold': 600,
                'high_velocity_chopper_mode': False,
                'freewheel_mode': 0,
                'under_voltage_mv': 17000,
                'under_voltage_hysteresis_mv': 500,
            }],
        ),
    ])
