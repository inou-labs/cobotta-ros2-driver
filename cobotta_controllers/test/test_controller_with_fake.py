# cobotta_controllers/CobottaController under a real controller_manager, with the arm
# (CobottaSystem) and the hand (CobottaHand) against one fake COBOTTA. Only 127.0.0.1; no robot.
#
#   1. ~/arm/hold answers held;
#   2. the hand moves and grips through ~/hand/move and ~/hand/grip while the arm is held;
#   3. ~/arm/resume and a trajectory from that start move the arm; meanwhile the hand refuses
#      (ARM_NOT_HELD);
#   4. once the trajectory ends and the arm is held again, the hand moves; ~/hand/stop answers;
#   5. cobotta_controllers/CobottaIoController over the IO component (CobottaIo): ~/state says
#      the motors are on, ~/io/read reads, ~/io/write writes a listed output and refuses another;
#   6. ~/power/enable and ~/power/clear_error (2026-12-22) are refused while the arm hardware holds
#      the arm (ARM_TAKEN), and nothing reaches the fake (it exits 3 on Motor or ClearError).
#
# Passing here says nothing about the real controller.
import math
import os
import random
import re
import tempfile
import time
import unittest

from builtin_interfaces.msg import Duration
from cobotta_msgs.msg import CobottaState, HandResult, HandState, IoResult
from cobotta_msgs.srv import (ArmHold, ArmResume, HandGrip, HandMove, HandStop, IoRead, IoWrite,
                              Power)
from control_msgs.action import FollowJointTrajectory
import launch
import launch.event_handlers
import launch_ros.actions
import launch_testing
import launch_testing.actions
import launch_testing.asserts
import pytest
import rclpy
from rclpy.action import ActionClient
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint

os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))
NS = 'cobotta_controllers_test'
CTRL = f'/{NS}/cobotta_controller'
IO_CTRL = f'/{NS}/cobotta_io_controller'
IO_COMMANDS = ['request_seq', 'request_kind', 'request_number', 'request_value']
IO_STATES = ['request_done', 'request_result', 'request_value', 'motor_on', 'error_count',
             'error_code', 'reading_seq', 'faulted']

JOINTS = [f'joint_{i}' for i in range(1, 7)]
HAND_COMMANDS = ['request_seq', 'request_kind', 'request_width_mm', 'request_speed_mm_s',
                 'request_force_n', 'stop_seq']
HAND_STATES = ['request_done', 'request_result', 'request_width_mm', 'stop_done', 'stop_result',
               'width_mm', 'moving', 'status', 'faulted', 'reading_seq',
               'stop_width_mm']


def urdf(port):
    links = '<link name="base_link"/>'
    for i in range(6):
        parent = 'base_link' if i == 0 else f'link{i}'
        links += (
            f'<link name="link{i + 1}"/><joint name="joint_{i + 1}" type="revolute">'
            f'<parent link="{parent}"/><child link="link{i + 1}"/><axis xyz="0 0 1"/>'
            '<limit lower="-3" upper="3" effort="1" velocity="1"/></joint>')
    common = {'robot_ip': '127.0.0.1', 'port': str(port), 'robot_type_name': 'CVR038A1-NV6-NN',
              'call_timeout_ms': '100'}
    arm = dict(common, max_step_rad='0.02', read_wait_ms='6', still_window_s='0.1',
               still_max_gap_s='0.05', resume_timeout_s='2.0', hand='true', io='true')
    hand = dict(common, command_timeout_ms='200', hand_min_width_mm='0',
                hand_max_width_mm='29.91', hand_max_speed_mm_s='47',
                hand_speed_at_full_mm_s='47', hand_max_force_n='10',
                hand_grip_speed_on_pendant_mm_s='5.5', hand_width_tolerance_mm='1.5',
                hand_settle_ms='100', hand_poll_ms='20', hand_motion_timeout_ms='15000')
    io = dict(common, io_writable_outputs='24,25', state_period_ms='50', power_timeout_ms='2000')

    def params(p):
        return ''.join(f'<param name="{k}">{v}</param>' for k, v in p.items())

    joints = ''.join(
        f'<joint name="joint_{i}"><param name="axis">{i}</param>'
        '<param name="min_rad">-2.5</param><param name="max_rad">2.5</param>'
        '<command_interface name="position"/><state_interface name="position"/></joint>'
        for i in range(1, 7))
    arm_gpio = ('<gpio name="arm"><command_interface name="hold_request"/>'
                '<command_interface name="resume_request"/>'
                + ''.join(f'<command_interface name="resume_start_{i}"/>' for i in range(1, 7))
                + '<state_interface name="held"/><state_interface name="faulted"/>'
                '<state_interface name="hold_done"/><state_interface name="still_held"/></gpio>')
    hand_gpio = ('<gpio name="hand">'
                 + ''.join(f'<command_interface name="{c}"/>' for c in HAND_COMMANDS)
                 + ''.join(f'<state_interface name="{s}"/>' for s in HAND_STATES) + '</gpio>')
    io_gpio = ('<gpio name="io">'
               + ''.join(f'<command_interface name="{c}"/>' for c in IO_COMMANDS)
               + ''.join(f'<state_interface name="{s}"/>' for s in IO_STATES) + '</gpio>')
    return (f'<?xml version="1.0"?><robot name="cobotta">{links}'
            '<ros2_control name="cobotta" type="system"><hardware>'
            f'<plugin>cobotta_driver/CobottaSystem</plugin>{params(arm)}</hardware>'
            f'{joints}{arm_gpio}</ros2_control>'
            '<ros2_control name="cobotta_hand" type="system"><hardware>'
            f'<plugin>cobotta_driver/CobottaHand</plugin>{params(hand)}</hardware>'
            f'{hand_gpio}</ros2_control>'
            '<ros2_control name="cobotta_io" type="system"><hardware>'
            f'<plugin>cobotta_driver/CobottaIo</plugin>{params(io)}</hardware>'
            f'{io_gpio}</ros2_control></robot>')


CONTROLLERS = f"""
/{NS}/controller_manager:
  ros__parameters:
    update_rate: 125
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    joint_trajectory_controller:
      type: joint_trajectory_controller/JointTrajectoryController
    cobotta_controller:
      type: cobotta_controllers/CobottaController
    cobotta_io_controller:
      type: cobotta_controllers/CobottaIoController
/{NS}/joint_trajectory_controller:
  ros__parameters:
    joints: {JOINTS}
    command_interfaces: [position]
    state_interfaces: [position]
/{NS}/cobotta_controller:
  ros__parameters:
    answer_timeout_s: 20.0
    hold_timeout_s: 2.0
    state_rate_hz: 20.0
/{NS}/cobotta_io_controller:
  ros__parameters:
    answer_timeout_s: 5.0
    state_rate_hz: 20.0
    power_answer_timeout_s: 30.0
"""


@pytest.mark.launch_test
def generate_test_description():
    controllers = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    controllers.write(CONTROLLERS)
    controllers.close()
    fake = launch.actions.ExecuteProcess(
        cmd=[os.environ['FAKE_COBOTTA'], '0'], output='screen', name='fake_cobotta')
    started = []

    def start_driver(event):
        found = re.search(rb'on 127\.0\.0\.1:(\d+)', event.text)
        if started or not found:
            return None
        started.append(True)
        description = {'robot_description': urdf(int(found.group(1)))}
        rsp = launch_ros.actions.Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            namespace=NS, parameters=[description], output='screen')
        cm = launch_ros.actions.Node(
            package='controller_manager', executable='ros2_control_node',
            namespace=NS, parameters=[controllers.name], output='screen')
        spawner = launch_ros.actions.Node(
            package='controller_manager', executable='spawner',
            arguments=['joint_state_broadcaster', 'joint_trajectory_controller',
                       'cobotta_controller', 'cobotta_io_controller', '-c', f'/{NS}/controller_manager',
                       '--controller-manager-timeout', '30'],
            output='screen')
        return [rsp, cm, launch.actions.TimerAction(period=2.0, actions=[spawner])]

    return launch.LaunchDescription([
        fake,
        launch.actions.RegisterEventHandler(launch.event_handlers.OnProcessIO(
            target_action=fake, on_stdout=start_driver)),
        launch_testing.actions.ReadyToTest(),
    ]), {'fake': fake}


class TestControllerWithFake(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_controller_with_fake')
        cls.positions = None
        cls.hand = None
        cls.state = None
        cls.node.create_subscription(CobottaState, f'{IO_CTRL}/state', cls._on_state, 10)
        cls.io_read = cls.node.create_client(IoRead, f'{IO_CTRL}/io/read')
        cls.io_write = cls.node.create_client(IoWrite, f'{IO_CTRL}/io/write')
        cls.power_enable = cls.node.create_client(Power, f'{IO_CTRL}/power/enable')
        cls.power_clear = cls.node.create_client(Power, f'{IO_CTRL}/power/clear_error')
        cls.node.create_subscription(JointState, f'/{NS}/joint_states', cls._on_joints, 10)
        cls.node.create_subscription(HandState, f'{CTRL}/hand/state', cls._on_hand, 10)
        cls.action = ActionClient(
            cls.node, FollowJointTrajectory,
            f'/{NS}/joint_trajectory_controller/follow_joint_trajectory')
        cls.move = cls.node.create_client(HandMove, f'{CTRL}/hand/move')
        cls.grip = cls.node.create_client(HandGrip, f'{CTRL}/hand/grip')
        cls.stop = cls.node.create_client(HandStop, f'{CTRL}/hand/stop')
        cls.hold = cls.node.create_client(ArmHold, f'{CTRL}/arm/hold')
        cls.resume = cls.node.create_client(ArmResume, f'{CTRL}/arm/resume')

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    @classmethod
    def _on_joints(cls, msg):
        by_name = dict(zip(msg.name, msg.position))
        if all(n in by_name for n in JOINTS):
            cls.positions = [by_name[n] for n in JOINTS]

    @classmethod
    def _on_hand(cls, msg):
        cls.hand = msg

    @classmethod
    def _on_state(cls, msg):
        cls.state = msg

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def wait_for(self, what, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if predicate():
                return
        self.fail(f'{what} did not happen in {timeout} s (hand: {self.hand})')

    def call(self, client, request, timeout=30.0):
        self.assertTrue(client.wait_for_service(timeout_sec=30.0), client.srv_name)
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        self.assertIsNotNone(future.result(), f'{client.srv_name} did not answer')
        return future.result()

    def fresh_positions(self, timeout=5.0):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            cls = type(self)
            cls.positions = None
            self.spin_for(0.05)
            if cls.positions and all(p == p for p in cls.positions):
                return list(cls.positions)
        self.fail('no joint reading')

    def hand_move(self, width_mm, speed_mm_s):
        return self.call(self.move, HandMove.Request(width_mm=width_mm, speed_mm_s=speed_mm_s))

    def test_hold_hand_resume_hand(self):
        self.assertTrue(self.action.wait_for_server(timeout_sec=30.0))
        self.wait_for('the hand ready', lambda: self.hand and self.hand.status == HandState.READY,
                      30.0)

        # 1. Held (the first activation may or may not have entered slave mode).
        held = self.call(self.hold, ArmHold.Request())
        self.assertTrue(held.held, held.message)
        self.spin_for(0.5)

        # 2. The hand while the arm is held. A move only opens (HandMoveA takes no force
        #    ceiling): narrower than open is not sent; it closes with a grip, then opens.
        r = self.hand_move(20.0, 20.0).result
        self.assertEqual(r.code, HandResult.WOULD_CLOSE, r.meaning)
        r = self.call(self.grip, HandGrip.Request(force_n=5.0)).result
        self.assertEqual(r.code, HandResult.EMPTY, r.meaning)
        r = self.hand_move(20.0, 20.0).result
        self.assertEqual(r.code, HandResult.DONE, r.meaning)
        self.assertAlmostEqual(r.width_mm, 20.0, delta=1.5)
        r = self.hand_move(29.91, 47.0).result
        self.assertEqual(r.code, HandResult.DONE, r.meaning)

        # 3. A resume and a trajectory from that start: the arm moves, and the hand refuses.
        here = self.fresh_positions()
        w = self.call(self.resume, ArmResume.Request(start_rad=here))
        self.assertTrue(w.written, w.message)
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = JOINTS
        for k in range(1, 11):
            p = JointTrajectoryPoint()
            p.positions = list(here)
            p.positions[0] = here[0] + 0.2 * k / 10
            t = 2.0 * k / 10
            p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            g.trajectory.points.append(p)
        future = self.action.send_goal_async(g)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        handle = future.result()
        self.assertTrue(handle and handle.accepted)
        self.wait_for('slave mode', lambda: self.hand and not self.hand.arm_held, 5.0)
        r = self.hand_move(20.0, 20.0).result
        self.assertEqual(r.code, HandResult.ARM_NOT_HELD, r.meaning)
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, result, timeout_sec=10.0)
        self.assertEqual(result.result().result.error_code,
                         FollowJointTrajectory.Result.SUCCESSFUL)
        self.assertAlmostEqual(self.fresh_positions()[0], here[0] + 0.2, delta=0.01)

        # 4. The trajectory ended: held again, and the hand moves.
        self.wait_for('held again', lambda: self.hand and self.hand.arm_held, 5.0)
        # The hand moves only once the held arm has also been read still (still_window_s).
        self.spin_for(0.5)
        r = self.call(self.grip, HandGrip.Request(force_n=5.0)).result
        self.assertEqual(r.code, HandResult.EMPTY, r.meaning)
        r = self.hand_move(25.0, 20.0).result
        self.assertEqual(r.code, HandResult.DONE, r.meaning)
        r = self.call(self.grip, HandGrip.Request(force_n=5.0)).result
        self.assertEqual(r.code, HandResult.EMPTY, r.meaning)

        # 5. A stop while a slow move waits for its answer: taken at once (the move's service
        #    holds no executor thread), and the move ends STOPPED.
        self.assertTrue(self.move.wait_for_service(timeout_sec=5.0))
        moving = self.move.call_async(HandMove.Request(width_mm=29.91, speed_mm_s=1.0))
        self.wait_for('the slow move', lambda: self.hand and self.hand.moving, 5.0)
        r = self.call(self.stop, HandStop.Request(), timeout=5.0).result
        self.assertEqual(r.code, HandResult.DONE, r.meaning)
        self.assertTrue(math.isfinite(r.width_mm))
        rclpy.spin_until_future_complete(self.node, moving, timeout_sec=5.0)
        self.assertIsNotNone(moving.result(), 'the move did not answer')
        self.assertEqual(moving.result().result.code, HandResult.STOPPED,
                         moving.result().result.meaning)
        self.assertLess(moving.result().result.width_mm, 15.0)
        self.assertTrue(math.isfinite(self.hand.width_mm))
        self.assertFalse(self.hand.faulted)

        # 6. The IO and the state (the arm is held).
        self.wait_for('the state', lambda: self.state and self.state.motor_known, 10.0)
        self.assertTrue(self.state.motor_on)
        self.assertTrue(self.state.errors_known)
        self.assertEqual(self.state.error_count, 0)
        self.assertFalse(self.state.faulted)
        r = self.call(self.io_read, IoRead.Request(number=9))
        self.assertEqual(r.result.code, IoResult.DONE, r.result.meaning)
        self.assertFalse(r.value)
        w = self.call(self.io_write, IoWrite.Request(number=25, value=True))
        self.assertEqual(w.result.code, IoResult.DONE, w.result.meaning)
        self.assertTrue(w.value_read)
        r = self.call(self.io_read, IoRead.Request(number=25))
        self.assertTrue(r.value)
        w = self.call(self.io_write, IoWrite.Request(number=26, value=True))
        self.assertEqual(w.result.code, IoResult.NOT_ALLOWED, w.result.meaning)

        # 7. Power while the arm hardware is active: refused, nothing sent (the fake would exit 3).
        for client in (self.power_enable, self.power_clear):
            p = self.call(client, Power.Request())
            self.assertEqual(p.result.code, IoResult.ARM_TAKEN, p.result.meaning)
            self.assertTrue(math.isnan(p.value_read))
        self.assertTrue(self.state.motor_on)


@launch_testing.post_shutdown_test()
class TestAfterShutdown(unittest.TestCase):

    def test_fake_received_nothing_forbidden(self, proc_info, fake):
        launch_testing.asserts.assertExitCodes(proc_info, process=fake)
