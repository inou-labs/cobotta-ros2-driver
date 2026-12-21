"""The ros2_control part of COBOTTA's robot description, from a hardware file (no ROS needed).

The hardware file (``cobotta_driver/config/cobotta_hardware_template.yaml``) has four sections:
``arm`` (CobottaSystem's parameters, with the connection), ``joints`` (each joint's travel),
``hand`` (CobottaHand's) and ``io`` (CobottaIo's). The connection keys are written once, in
``arm``, and copied to the hand and the IO: the driver matches the three by ``robot_ip:port``.
The values are checked by the driver (it refuses to start on a missing or bad one); here only
the shape is checked, so that a file that leaves out a part does not start a COBOTTA without it.
"""

from __future__ import annotations

import math
from typing import Any
from xml.sax.saxutils import escape, quoteattr

JOINTS = tuple(f'joint_{i}' for i in range(1, 7))
# Written once, in arm; the hand and the IO get the same.
CONNECTION = ('robot_ip', 'port', 'robot_type_name', 'provider', 'machine', 'option', 'robot_name')
ARM_COMMANDS = ('hold_request', 'resume_request') + tuple(f'resume_start_{i}' for i in range(1, 7))
ARM_STATES = ('held', 'faulted', 'hold_done', 'still_held')
HAND_COMMANDS = ('request_seq', 'request_kind', 'request_width_mm', 'request_speed_mm_s',
                 'request_force_n', 'stop_seq')
HAND_STATES = ('request_done', 'request_result', 'request_width_mm', 'stop_done', 'stop_result',
               'width_mm', 'moving', 'status', 'faulted', 'reading_seq', 'stop_width_mm')
IO_COMMANDS = ('request_seq', 'request_kind', 'request_number', 'request_value')
IO_STATES = ('request_done', 'request_result', 'request_value', 'motor_on', 'error_count',
             'error_code', 'reading_seq', 'faulted')


class HardwareFileError(ValueError):
    """The hardware file does not have the shape this description needs."""


def _section(settings: dict[str, Any], name: str) -> dict[str, Any]:
    section = settings.get(name)
    if not isinstance(section, dict) or not section:
        raise HardwareFileError(f'the hardware file has no "{name}" section')
    return section


def _text(value: Any) -> str:
    if isinstance(value, bool):  # YAML true/false: the driver takes the words "true"/"false"
        return 'true' if value else 'false'
    if value is None:
        return ''
    return str(value)


def _params(values: dict[str, Any]) -> str:
    return ''.join(f'<param name={quoteattr(str(k))}>{escape(_text(v))}</param>' for k, v in values.items())


def _gpio(name: str, commands: tuple[str, ...], states: tuple[str, ...]) -> str:
    return (f'<gpio name="{name}">'
            + ''.join(f'<command_interface name="{c}"/>' for c in commands)
            + ''.join(f'<state_interface name="{s}"/>' for s in states) + '</gpio>')


def ros2_control(settings: dict[str, Any]) -> str:
    """The three <ros2_control> elements (arm, hand, IO) for these settings."""
    if not isinstance(settings, dict):
        raise HardwareFileError('the hardware file is not a mapping')
    unknown = sorted(set(settings) - {'arm', 'joints', 'hand', 'io'})
    if unknown:
        raise HardwareFileError(f'unknown sections in the hardware file: {", ".join(unknown)}')
    arm = _section(settings, 'arm')
    joints = _section(settings, 'joints')
    hand = _section(settings, 'hand')
    io = _section(settings, 'io')
    # This bringup always starts the hand and the IO (cobotta_controller needs the hand's GPIO).
    for part in ('hand', 'io'):
        if _text(arm.get(part)) != 'true':
            raise HardwareFileError(f'arm.{part} must be "true": this bringup starts the {part}')
    for name, section in (('hand', hand), ('io', io)):
        repeated = sorted(set(section) & set(CONNECTION))
        if repeated:
            raise HardwareFileError(
                f'{name} repeats {", ".join(repeated)}: the connection is written once, in arm')
    if sorted(joints) != sorted(JOINTS):
        raise HardwareFileError(f'joints must be exactly {", ".join(JOINTS)}')
    joint_xml = ''
    for axis, name in enumerate(JOINTS, start=1):
        travel = joints[name]
        if not isinstance(travel, dict) or sorted(travel) != ['max_rad', 'min_rad']:
            raise HardwareFileError(f'joints.{name} must have min_rad and max_rad (and nothing else)')
        low, high = travel['min_rad'], travel['max_rad']
        if not all(isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)
                   for v in (low, high)) or low >= high:
            raise HardwareFileError(f'joints.{name}: min_rad must be a number below max_rad')
        joint_xml += (f'<joint name="{name}">'
                      + _params({'axis': axis, 'min_rad': low, 'max_rad': high})
                      + '<command_interface name="position"/><state_interface name="position"/></joint>')
    connection = {k: arm[k] for k in CONNECTION if k in arm}
    return (
        '<ros2_control name="cobotta" type="system"><hardware>'
        f'<plugin>cobotta_driver/CobottaSystem</plugin>{_params(arm)}</hardware>'
        f'{joint_xml}{_gpio("arm", ARM_COMMANDS, ARM_STATES)}</ros2_control>'
        '<ros2_control name="cobotta_hand" type="system"><hardware>'
        f'<plugin>cobotta_driver/CobottaHand</plugin>{_params({**connection, **hand})}</hardware>'
        f'{_gpio("hand", HAND_COMMANDS, HAND_STATES)}</ros2_control>'
        '<ros2_control name="cobotta_io" type="system"><hardware>'
        f'<plugin>cobotta_driver/CobottaIo</plugin>{_params({**connection, **io})}</hardware>'
        f'{_gpio("io", IO_COMMANDS, IO_STATES)}</ros2_control>'
    )


def description(urdf: str, settings: dict[str, Any]) -> str:
    """The arm's URDF (links and joints, no ros2_control) with the three <ros2_control> added."""
    if '<ros2_control' in urdf:
        raise HardwareFileError('the URDF already has a <ros2_control>; give one with links and joints only')
    end = urdf.rfind('</robot>')
    if end < 0:
        raise HardwareFileError('the URDF has no </robot>')
    return urdf[:end] + ros2_control(settings) + urdf[end:]
