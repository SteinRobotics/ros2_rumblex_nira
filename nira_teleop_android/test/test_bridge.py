"""Exercise the actual socket framing without an adapter or an active ROS graph."""
import json
import socket
from pathlib import Path
from unittest.mock import Mock, patch

import pytest

from nira_teleop.sequence_catalog import load_catalog
from nira_teleop_android.bridge import Profile
from nira_teleop_android.session import Session


@pytest.mark.parametrize('diagnostic', [True, False])
def test_socket_session_and_disconnect(diagnostic, monkeypatch):
    bridge = Profile.__new__(Profile)
    bridge.node = Mock()
    bridge.publisher = Mock()
    bridge.diagnostic = diagnostic
    bridge.state = dict(battery_v=12.4, servo_max_c=32,
                        modes=['combined'], mode='combined', face=False, level=False, ready=True)
    bridge.actions = ['look_left']
    bridge.activity = 'NO_REQUEST'
    bridge.updated = 1
    bridge.session = Session()
    bridge.sock, phone = socket.socketpair()
    bridge.sock.setblocking(False)
    phone.settimeout(1)
    module = 'nira_teleop_android.bridge'
    monkeypatch.setattr(module + '.rclpy.ok', lambda: True)
    monkeypatch.setattr(module + '.rclpy.spin_once', lambda *args, **kwargs: None)
    with phone, patch(module + '.monotonic_ns') as now:
        for i, axes in enumerate(([0] * 4, [0, 0.6, 0, 0]), start=1):
            now.return_value = i * 50_000_000
            assert bridge.tick()
            poll = json.loads(phone.recv(4096))
            assert poll['id'] == i and poll['ready'] == (i == 2)
            assert (poll['battery_v'], poll['servo_max_c']) == (12.4, 32)
            frame = dict(v=1, id=i, command='', axes=axes)
            phone.sendall((json.dumps(frame) + '\n').encode())
            assert bridge.tick()
            if not diagnostic:
                published = bridge.publisher.publish.call_args.args[0]
                assert json.loads(published.data)['axes'] == axes
        phone.shutdown(socket.SHUT_WR)
        assert bridge.tick()
        assert bridge.sock is None
        if diagnostic:
            bridge.publisher.publish.assert_not_called()
        else:
            assert bridge.publisher.publish.call_args.args[0].data == 'stop'


def test_dashboard_actions_from_repository_catalog():
    directory = Path(__file__).resolve().parents[2] / 'nira_brain/config/sequences'
    catalog = load_catalog(directory)
    node = Mock()
    node.declare_parameter.side_effect = [Mock(value='AA:BB:CC:DD:EE:FF'), Mock(value=True)]
    with patch('dbus.service.Object.__init__', return_value=None), \
            patch('nira_teleop_android.bridge.installed_catalog', return_value=catalog):
        profile = Profile(None, node, None)
    assert {'dance_standard', 'dance_dancing_street', 'dance_epic',
            'dance_hot_dogs_for_breakfast', 'dance_metal', 'dance_rock',
            'dance_excess_party', 'flying', 'bite', 'high_five',
            'bow', 'clap', 'stomp'} <= set(profile.actions)
    assert 'calibrate' not in profile.actions
