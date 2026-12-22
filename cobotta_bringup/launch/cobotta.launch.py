"""COBOTTA with cobotta_driver: ros2_control (arm, hand, IO), the controllers, robot_state_publisher.

  ros2 launch cobotta_bringup cobotta.launch.py hardware_file:=<settings.yaml>

The hardware file is cobotta_driver/config/cobotta_hardware_template.yaml filled in for this
room's COBOTTA. This drives the real arm: the motors are switched and errors cleared only when the
supervisor asks through ~/power/* (and only where the hardware file writes io.power_timeout_ms;
the template's 0 refuses them), and nothing moves until a trajectory comes through arm_controller
after the supervisor's ~/arm/resume.
"""

import yaml
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

from cobotta_bringup.description import description

CONTROLLERS = ['joint_state_broadcaster', 'arm_controller', 'cobotta_controller',
               'cobotta_io_controller']


def _robot(context, *args, **kwargs):
    hardware_file = LaunchConfiguration('hardware_file').perform(context)
    if not hardware_file:
        raise RuntimeError('COBOTTA: hardware_file:=<settings> is required (copy '
                           'cobotta_driver/config/cobotta_hardware_template.yaml and fill it in)')
    with open(hardware_file, encoding='utf-8') as f:
        settings = yaml.safe_load(f)
    with open(LaunchConfiguration('description_file').perform(context), encoding='utf-8') as f:
        urdf = f.read()
    robot_description = {'robot_description': description(urdf, settings)}
    return [
        LogInfo(msg=f'COBOTTA: COMMANDING THE REAL ARM at {settings["arm"].get("robot_ip")} '
                f'({hardware_file}). Keep the emergency stop at hand.'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[robot_description], output='both'),
        Node(package='controller_manager', executable='ros2_control_node',
             parameters=[LaunchConfiguration('controllers_file')], output='screen'),
        Node(package='controller_manager', executable='spawner',
             arguments=CONTROLLERS + ['--controller-manager', '/controller_manager',
                                      '--controller-manager-timeout', '30'],
             output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('hardware_file', default_value='',
                              description="The COBOTTA's settings (required)."),
        DeclareLaunchArgument(
            'description_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('grinding_robot_description'), 'urdf', 'cobotta',
                'cobotta_with_pestle.urdf']),
            description='A URDF with the links and joints only (no ros2_control).'),
        DeclareLaunchArgument(
            'controllers_file',
            default_value=PathJoinSubstitution([
                FindPackageShare('cobotta_bringup'), 'config', 'cobotta_controllers.yaml'])),
        OpaqueFunction(function=_robot),
    ])
