from pathlib import Path
from unittest.mock import Mock

import pytest
import yaml

pygame = pytest.importorskip('pygame')
pytest.importorskip('rclpy')
pytest.importorskip('nira_interfaces.msg')
from rclpy.time import Time
from nira_teleop.controller_state import BUTTONS, ControllerState, PayloadTracker
from nira_teleop.controller_publisher import ControllerNode
from nira_teleop.node_teleop import NodeTeleop, read_axes


def test_controller_layouts_and_axis_signs():
    path = Path(__file__).parents[1] / 'config/nira/controllers.yaml'
    joystick = Mock()
    joystick.get_axis.side_effect = [0.001, -1.0, -0.5, 0.7].__getitem__
    joystick.get_hat.return_value = (1, -1)
    for layout in yaml.safe_load(path.read_text()).values():
        buttons = layout['buttons']
        assert set(buttons) <= set(BUTTONS)
        assert len(set(buttons.values())) == len(buttons)
        state = ControllerState()
        read_axes(state, joystick, layout, 1)
        assert state.axes() == dict(left_stick_horizontal=0, left_stick_vertical=1,
                                    right_stick_horizontal=-0.5, right_stick_vertical=-0.7,
                                    dpad_horizontal=1, dpad_vertical=-1)


@pytest.mark.parametrize('button', ['a', 'b', 'x'])
def test_quick_taps_other_devices_and_disconnect(monkeypatch, button):
    node = Mock(device=2, buttons={3: button}, state=ControllerState(), layout={'axes': {}})
    node.now_seconds.return_value = 1
    node.joystick.get_numhats.return_value = 0
    node.tracker = PayloadTracker()
    node.get_clock.return_value.now.return_value = Time(seconds=1)
    node.publish_state.side_effect = lambda **kwargs: ControllerNode.publish_state(node, **kwargs)
    events = [pygame.event.Event(kind, instance_id=device, button=3) for device in (1, 2, 2)
              for kind in (pygame.JOYBUTTONDOWN, pygame.JOYBUTTONUP)]
    monkeypatch.setattr(pygame.event, 'get', lambda: events)
    NodeTeleop.poll(node)
    samples = [call.args[0] for call in node.pub.publish.call_args_list]
    assert [getattr(sample, f'button_{button}') for sample in samples] == [True, True, False]
    assert all(sample.header.stamp.sec == 1 for sample in samples)
    events.append(pygame.event.Event(pygame.JOYDEVICEREMOVED, instance_id=2))
    with pytest.raises(RuntimeError, match='disconnected'):
        NodeTeleop.poll(node)
