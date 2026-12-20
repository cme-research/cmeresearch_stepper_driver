# Copyright 2026 CME Research
# SPDX-License-Identifier: GPL-3.0-only
"""
Software e-stop and robot-state heartbeat in velocity mode (hw_simulation).

* emergency_stop on the robot state topic stops the wheel at once and every
  velocity command is ignored until the state clears.
* Without robot state for state_timeout (1 s) the wheel stops as well, even
  while commands keep arriving; a node that never receives a robot state stops
  once the timeout since start has passed.
"""

import time
import unittest

from cmeresearch_msgs.msg import RobotState, TinkerStepperCommand, TinkerStepperFeedback
import launch
import launch_ros.actions
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

ROBOT_STATE = '/gate_test/robot_state'
STATE_TIMEOUT = 1.0
# 1 rad/s at 200 steps/rev x 8 microsteps, gear 1: 1600 / 2pi = 254.6 -> 255
MOVING = 255.0


@pytest.mark.launch_test
def generate_test_description():
    node = launch_ros.actions.Node(
        package='cmeresearch_stepper_driver',
        executable='stepper_driver_node',
        namespace='gate',
        parameters=[{
            'hw_simulation': True,
            'max_step_vel': 3000,
            'wheel_name': 'front_left',
            'robot_state_topic': ROBOT_STATE,
            'state_timeout': STATE_TIMEOUT,
            'command_timeout': 0.0,
        }],
    )
    lonely = launch_ros.actions.Node(
        package='cmeresearch_stepper_driver',
        executable='stepper_driver_node',
        namespace='lonely',
        parameters=[{
            'hw_simulation': True,
            'wheel_name': 'lonely',
            'robot_state_topic': '/lonely_test/robot_state',   # nobody publishes here
            'state_timeout': STATE_TIMEOUT,
            'command_timeout': 0.0,
        }],
    )
    return (launch.LaunchDescription([node, lonely, launch_testing.actions.ReadyToTest()]),
            {'node': node})


class TestStopGate(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()

    @classmethod
    def tearDownClass(cls):
        rclpy.shutdown()

    def setUp(self):
        self.node = rclpy.create_node('stop_gate_test')
        self.feedback = []
        self.node.create_subscription(
            TinkerStepperFeedback, '/gate/drive_output', self.feedback.append, 50)
        self.lonely_feedback = []
        self.node.create_subscription(
            TinkerStepperFeedback, '/lonely/drive_output', self.lonely_feedback.append, 50)
        self.cmd_pub = self.node.create_publisher(TinkerStepperCommand, '/gate/drive_input', 10)
        self.lonely_cmd_pub = self.node.create_publisher(
            TinkerStepperCommand, '/lonely/drive_input', 10)
        self.state_pub = self.node.create_publisher(
            RobotState, ROBOT_STATE,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                       reliability=ReliabilityPolicy.RELIABLE))
        self.state = RobotState.STATE_IDLE
        self.heartbeat = True
        self.last_heartbeat = 0.0

    def tearDown(self):
        self.node.destroy_node()

    def tick(self, velocity=None):
        """Spin once; send the 200 ms heartbeat and, if given, a velocity command."""
        now = time.monotonic()
        if self.heartbeat and now - self.last_heartbeat >= 0.2:
            self.state_pub.publish(RobotState(state=self.state))
            self.last_heartbeat = now
        if velocity is not None:
            self.cmd_pub.publish(TinkerStepperCommand(velocity=float(velocity)))
        rclpy.spin_once(self.node, timeout_sec=0.02)

    def run_for(self, seconds, velocity=None, until=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.tick(velocity)
            if until is not None and until():
                return True
        return False

    def velocity(self):
        return self.feedback[-1].current_velocity if self.feedback else None

    def drive(self):
        ok = self.run_for(5.0, velocity=1.0, until=lambda: self.velocity() == MOVING)
        self.assertTrue(ok, f'wheel did not start, last feedback {self.velocity()}')

    def test_emergency_stop_blocks_until_cleared(self):
        self.drive()
        self.state = RobotState.STATE_EMERGENCY_STOP
        self.state_pub.publish(RobotState(state=self.state))
        t0 = time.monotonic()
        stopped = self.run_for(2.0, velocity=1.0, until=lambda: self.velocity() == 0.0)
        self.assertTrue(stopped, 'e-stop did not stop the wheel')
        self.assertLess(time.monotonic() - t0, 0.3, 'e-stop must brake immediately')
        # Commands keep arriving but are ignored.
        self.run_for(1.0, velocity=1.0)
        self.assertEqual(self.velocity(), 0.0)
        # Leaving e-stop: only a new command moves the wheel again.
        self.state = RobotState.STATE_IDLE
        self.state_pub.publish(RobotState(state=self.state))
        self.run_for(0.3)
        self.assertEqual(self.velocity(), 0.0)
        self.drive()

    def test_heartbeat_loss_stops_the_wheel(self):
        self.drive()
        self.heartbeat = False
        t0 = time.monotonic()
        stopped = self.run_for(3.0, velocity=1.0, until=lambda: self.velocity() == 0.0)
        elapsed = time.monotonic() - t0
        self.assertTrue(stopped, 'wheel kept turning without robot state')
        self.assertGreater(elapsed, 0.6, 'stopped before state_timeout')
        self.assertLess(elapsed, 1.6, 'state_timeout 1 s not honoured')
        self.run_for(0.5, velocity=1.0)
        self.assertEqual(self.velocity(), 0.0)
        # Heartbeat back: commands are accepted again.
        self.heartbeat = True
        self.drive()

    def test_no_state_machine_stops_after_timeout_since_start(self):
        # The lonely node never receives a robot state. Wait for discovery first
        # (slow on CI runners), then keep commanding for longer than the timeout.
        def spin_commanding(seconds, until=None):
            end = time.monotonic() + seconds
            while time.monotonic() < end and not (until and until()):
                self.lonely_cmd_pub.publish(TinkerStepperCommand(velocity=1.0))
                rclpy.spin_once(self.node, timeout_sec=0.02)
        spin_commanding(10.0, until=lambda: bool(self.lonely_feedback))
        self.assertTrue(self.lonely_feedback, 'no feedback from the lonely node')
        spin_commanding(STATE_TIMEOUT + 0.5)
        self.assertTrue(all(fb.current_velocity == 0.0 for fb in self.lonely_feedback[-10:]))
