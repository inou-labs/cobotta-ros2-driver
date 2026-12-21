import copy
import xml.etree.ElementTree as ET

import pytest

from cobotta_bringup.description import (
    ARM_COMMANDS, HAND_COMMANDS, HAND_STATES, IO_COMMANDS, IO_STATES, HardwareFileError,
    description, ros2_control)

URDF = '<?xml version="1.0"?><robot name="cobotta"><link name="base_link"/></robot>'
SETTINGS = {
    'arm': {'robot_ip': '192.168.56.11', 'port': 5007, 'robot_type_name': 'CVR038A1-NV6-NN',
            'hand': 'true', 'io': 'true', 'max_step_rad': 0.02, 'option': ''},
    'joints': {f'joint_{i}': {'min_rad': -1.0 - i, 'max_rad': 1.0 + i} for i in range(1, 7)},
    'hand': {'hand_max_width_mm': 29.91},
    'io': {'io_writable_outputs': '24,25'},
}


def parts(settings=SETTINGS):
    robot = ET.fromstring(description(URDF, settings))
    return {rc.get('name'): rc for rc in robot.findall('ros2_control')}


def params(rc):
    return {p.get('name'): p.text or '' for p in rc.find('hardware').findall('param')}


def test_three_parts_with_their_plugins():
    found = parts()
    assert sorted(found) == ['cobotta', 'cobotta_hand', 'cobotta_io']
    assert found['cobotta'].find('hardware/plugin').text == 'cobotta_driver/CobottaSystem'
    assert found['cobotta_hand'].find('hardware/plugin').text == 'cobotta_driver/CobottaHand'
    assert found['cobotta_io'].find('hardware/plugin').text == 'cobotta_driver/CobottaIo'


def test_the_connection_is_copied_to_the_hand_and_the_io():
    found = parts()
    for name in ('cobotta_hand', 'cobotta_io'):
        p = params(found[name])
        assert p['robot_ip'] == '192.168.56.11'
        assert p['port'] == '5007'
        assert p['robot_type_name'] == 'CVR038A1-NV6-NN'
        assert 'max_step_rad' not in p  # the arm's own keys stay with the arm
    assert params(found['cobotta_io'])['io_writable_outputs'] == '24,25'


def test_joints_in_axis_order_with_their_travel():
    joints = parts()['cobotta'].findall('joint')
    assert [j.get('name') for j in joints] == [f'joint_{i}' for i in range(1, 7)]
    for axis, joint in enumerate(joints, start=1):
        p = {q.get('name'): q.text for q in joint.findall('param')}
        assert p == {'axis': str(axis), 'min_rad': str(-1.0 - axis), 'max_rad': str(1.0 + axis)}


def test_the_gpio_the_controllers_claim():
    found = parts()
    arm = found['cobotta'].find('gpio')
    assert [c.get('name') for c in arm.findall('command_interface')] == list(ARM_COMMANDS)
    hand = found['cobotta_hand'].find('gpio')
    assert [c.get('name') for c in hand.findall('command_interface')] == list(HAND_COMMANDS)
    assert [s.get('name') for s in hand.findall('state_interface')] == list(HAND_STATES)
    io = found['cobotta_io'].find('gpio')
    assert [c.get('name') for c in io.findall('command_interface')] == list(IO_COMMANDS)
    assert [s.get('name') for s in io.findall('state_interface')] == list(IO_STATES)


def test_yaml_booleans_become_the_words_the_driver_takes():
    s = copy.deepcopy(SETTINGS)
    s['arm']['hand'] = True
    s['arm']['io'] = True
    assert params(parts(s)['cobotta'])['hand'] == 'true'


def test_values_are_escaped():
    s = copy.deepcopy(SETTINGS)
    s['arm']['option'] = '<a&b>'
    assert params(parts(s)['cobotta'])['option'] == '<a&b>'


@pytest.mark.parametrize('change, words', [
    (lambda s: s.pop('hand'), 'no "hand" section'),
    (lambda s: s.pop('io'), 'no "io" section'),
    (lambda s: s.pop('joints'), 'no "joints" section'),
    (lambda s: s.update(extra={'a': 1}), 'unknown sections'),
    (lambda s: s['arm'].update(hand='false'), 'arm.hand must be "true"'),
    (lambda s: s['arm'].pop('io'), 'arm.io must be "true"'),
    (lambda s: s['hand'].update(robot_ip='10.0.0.1'), 'hand repeats robot_ip'),
    (lambda s: s['joints'].pop('joint_6'), 'joints must be exactly'),
    (lambda s: s['joints'].update(joint_1={'min_rad': 1.0, 'max_rad': -1.0}), 'joints.joint_1'),
    (lambda s: s['joints'].update(joint_2={'min_rad': -1.0}), 'joints.joint_2'),
    (lambda s: s['joints'].update(joint_3={'min_rad': float('nan'), 'max_rad': 1.0}), 'joints.joint_3'),
    (lambda s: s['joints'].update(joint_4={'min_rad': True, 'max_rad': 1.0}), 'joints.joint_4'),
])
def test_a_file_that_leaves_out_a_part_is_refused(change, words):
    s = copy.deepcopy(SETTINGS)
    change(s)
    with pytest.raises(HardwareFileError, match=words):
        ros2_control(s)


def test_a_urdf_that_already_has_ros2_control_is_refused():
    with pytest.raises(HardwareFileError, match='already has'):
        description('<robot><ros2_control name="x"/></robot>', SETTINGS)


def test_the_template_has_this_shape():
    from pathlib import Path
    import yaml
    template = (Path(__file__).resolve().parents[2] / 'cobotta_driver' / 'config'
                / 'cobotta_hardware_template.yaml')
    if not template.exists():
        pytest.skip(f'{template} is not beside this package')
    settings = yaml.safe_load(template.read_text(encoding='utf-8'))
    assert sorted(parts(settings)) == ['cobotta', 'cobotta_hand', 'cobotta_io']
