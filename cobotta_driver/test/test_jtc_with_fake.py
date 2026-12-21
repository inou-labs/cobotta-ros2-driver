# The arm under a real controller_manager and joint_trajectory_controller, against the fake
# COBOTTA (design §段階 2: "偽の COBOTTA で JTC が回ること"). Only 127.0.0.1; no robot.
#
#   1. a trajectory runs and the arm follows it;
#   2. cancelling it mid-move stops the arm: the driver leaves slave mode and stays out;
#   3. a new goal without a resume does not move the arm;
#   4. a resume through the `arm` GPIO (gpio_controllers/GpioCommandController, standing in for
#      the supervisor's service until 段階 3) for that goal's start lets it move again.
#
# Passing here says nothing about the real controller.
import os
import random
import re
import tempfile
import time
import unittest

from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
from control_msgs.msg import DynamicInterfaceGroupValues, InterfaceValue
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

# Kept off any real robot's ROS graph: this machine only, a domain of its own, and its own
# namespace, all set before rclpy starts and inherited by every process the launch starts.
os.environ['ROS_AUTOMATIC_DISCOVERY_RANGE'] = 'LOCALHOST'
os.environ['ROS_DOMAIN_ID'] = str(random.randint(150, 200))
NS = 'cobotta_driver_test'

JOINTS = [f'joint_{i}' for i in range(1, 7)]


def urdf(port):
    links = '<link name="base_link"/>'
    for i in range(6):
        parent = 'base_link' if i == 0 else f'link{i}'
        links += (
            f'<link name="link{i + 1}"/><joint name="joint_{i + 1}" type="revolute">'
            f'<parent link="{parent}"/><child link="link{i + 1}"/><axis xyz="0 0 1"/>'
            '<limit lower="-3" upper="3" effort="1" velocity="1"/></joint>')
    params = {
        'robot_ip': '127.0.0.1', 'port': str(port), 'robot_type_name': 'CVR038A1-NV6-NN',
        'max_step_rad': '0.02', 'call_timeout_ms': '100', 'read_wait_ms': '6',
        'still_window_s': '0.1', 'still_max_gap_s': '0.05', 'resume_timeout_s': '2.0',
        'hand': 'false',
        'io': 'false',
    }
    hw = ''.join(f'<param name="{k}">{v}</param>' for k, v in params.items())
    joints = ''.join(
        f'<joint name="joint_{i}"><param name="axis">{i}</param>'
        '<param name="min_rad">-2.5</param><param name="max_rad">2.5</param>'
        '<command_interface name="position"/><state_interface name="position"/></joint>'
        for i in range(1, 7))
    gpio = ('<gpio name="arm"><command_interface name="hold_request"/>'
            '<command_interface name="resume_request"/>'
            + ''.join(f'<command_interface name="resume_start_{i}"/>' for i in range(1, 7))
            + '<state_interface name="held"/><state_interface name="faulted"/>'
            '<state_interface name="hold_done"/><state_interface name="still_held"/></gpio>')
    return (f'<?xml version="1.0"?><robot name="cobotta">{links}'
            '<ros2_control name="cobotta" type="system"><hardware>'
            f'<plugin>cobotta_driver/CobottaSystem</plugin>{hw}</hardware>{joints}{gpio}'
            '</ros2_control></robot>')


GPIO_COMMANDS = ['hold_request', 'resume_request'] + [f'resume_start_{i}' for i in range(1, 7)]

CONTROLLERS = f"""
/{NS}/controller_manager:
  ros__parameters:
    update_rate: 125
    joint_state_broadcaster:
      type: joint_state_broadcaster/JointStateBroadcaster
    joint_trajectory_controller:
      type: joint_trajectory_controller/JointTrajectoryController
    arm_gpio:
      type: gpio_controllers/GpioCommandController
/{NS}/joint_trajectory_controller:
  ros__parameters:
    joints: {JOINTS}
    command_interfaces: [position]
    state_interfaces: [position]
/{NS}/arm_gpio:
  ros__parameters:
    gpios: [arm]
    command_interfaces:
      arm:
        - interfaces: {GPIO_COMMANDS}
    state_interfaces:
      arm:
        - interfaces: [held, faulted, hold_done, still_held]
"""


@pytest.mark.launch_test
def generate_test_description():
    controllers = tempfile.NamedTemporaryFile('w', suffix='.yaml', delete=False)
    controllers.write(CONTROLLERS)
    controllers.close()
    # The fake takes any free port and says which. The driver is started only then, pointed at
    # that port, which the fake holds open: it never connects to something else listening on
    # a fixed port (a forward to a real controller, say).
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
            arguments=['joint_state_broadcaster', 'joint_trajectory_controller', 'arm_gpio',
                       '-c', f'/{NS}/controller_manager', '--controller-manager-timeout', '30'],
            output='screen')
        return [rsp, cm, launch.actions.TimerAction(period=2.0, actions=[spawner])]

    return launch.LaunchDescription([
        fake,
        launch.actions.RegisterEventHandler(launch.event_handlers.OnProcessIO(
            target_action=fake, on_stdout=start_driver)),
        launch_testing.actions.ReadyToTest(),
    ]), {'fake': fake}


class TestJtcWithFake(unittest.TestCase):

    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node('test_jtc_with_fake')
        cls.positions = None
        cls.held = None
        cls.node.create_subscription(JointState, f'/{NS}/joint_states', cls._on_joints, 10)
        cls.node.create_subscription(
            DynamicInterfaceGroupValues, f'/{NS}/arm_gpio/gpio_states', cls._on_gpio, 10)
        cls.gpio = cls.node.create_publisher(
            DynamicInterfaceGroupValues, f'/{NS}/arm_gpio/commands', 10)
        cls.action = ActionClient(
            cls.node, FollowJointTrajectory,
            f'/{NS}/joint_trajectory_controller/follow_joint_trajectory')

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
    def _on_gpio(cls, msg):
        for group, values in zip(msg.interface_groups, msg.interface_values):
            if group == 'arm' and 'held' in values.interface_names:
                cls.held = values.values[values.interface_names.index('held')]

    def wait_held(self, held, timeout):
        # The driver's own `arm/held` (1 outside slave mode).
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)
            if self.held == (1.0 if held else 0.0):
                return
        self.fail(f'arm/held did not become {held} (it is {self.held})')

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def fresh_positions(self, timeout=5.0):
        # A reading that is a number (a missed cycle is NaN).
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            cls = type(self)  # the callbacks write the class's attributes
            cls.positions = None
            self.spin_for(0.05)
            if cls.positions and all(p == p for p in cls.positions):
                return list(cls.positions)
        self.fail('no joint reading')

    def goal(self, start, joint1_by_rad, seconds):
        g = FollowJointTrajectory.Goal()
        g.trajectory.joint_names = JOINTS
        steps = 10
        for k in range(1, steps + 1):
            p = JointTrajectoryPoint()
            p.positions = list(start)
            p.positions[0] = start[0] + joint1_by_rad * k / steps
            t = seconds * k / steps
            p.time_from_start = Duration(sec=int(t), nanosec=int((t % 1) * 1e9))
            g.trajectory.points.append(p)
        future = self.action.send_goal_async(g)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=5.0)
        handle = future.result()
        self.assertTrue(handle and handle.accepted)
        return handle

    def resume(self, start, counter):
        m = DynamicInterfaceGroupValues()
        m.interface_groups = ['arm']
        m.interface_values = [InterfaceValue(
            interface_names=GPIO_COMMANDS, values=[0.0, float(counter)] + list(start))]
        self.gpio.publish(m)

    def test_run_cancel_hold_resume(self):
        self.assertTrue(self.action.wait_for_server(timeout_sec=30.0))
        self.wait_held(False, 30.0)
        start = self.fresh_positions()

        # 1 + 2: a move of 0.4 rad over 4 s, cancelled after 1.5 s.
        handle = self.goal(start, 0.4, 4.0)
        self.spin_for(1.5)
        moved = self.fresh_positions()
        self.assertGreater(moved[0] - start[0], 0.05, 'the arm did not follow the trajectory')
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=5.0)
        self.wait_held(True, 5.0)
        stopped = self.fresh_positions()
        self.assertLess(stopped[0] - start[0], 0.35, 'the arm did not stop at the cancel')
        self.spin_for(1.0)
        self.assertAlmostEqual(self.fresh_positions()[0], stopped[0], delta=1e-6)

        # 3: a new goal without a resume: the arm stays where it is.
        handle = self.goal(stopped, 0.2, 2.0)
        self.spin_for(1.5)
        self.assertEqual(self.held, 1.0)
        self.assertAlmostEqual(self.fresh_positions()[0], stopped[0], delta=1e-6)
        cancel = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(self.node, cancel, timeout_sec=5.0)
        self.spin_for(0.5)

        # 4: a resume for the start of the next goal, then the goal: it moves.
        here = self.fresh_positions()
        self.resume(here, 1)
        self.spin_for(0.1)
        handle = self.goal(here, 0.2, 2.0)
        self.wait_held(False, 5.0)
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self.node, result, timeout_sec=10.0)
        self.assertEqual(result.result().result.error_code,
                         FollowJointTrajectory.Result.SUCCESSFUL)
        self.spin_for(0.5)
        self.assertAlmostEqual(self.fresh_positions()[0], here[0] + 0.2, delta=0.01)


@launch_testing.post_shutdown_test()
class TestAfterShutdown(unittest.TestCase):

    def test_fake_received_nothing_forbidden(self, proc_info, fake):
        # The fake exits 3 when it was sent Motor, ClearError, ResetStoState and the rest.
        launch_testing.asserts.assertExitCodes(proc_info, process=fake)
