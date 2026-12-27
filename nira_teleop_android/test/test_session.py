import json
from pathlib import Path

import pytest

from nira_teleop_android.session import Session, TIMEOUT_NS

FIXTURES = Path(__file__).resolve().parents[2] / 'protocol' / 'fixtures'
POLL = json.loads((FIXTURES / 'poll.json').read_text())
INPUT = json.loads((FIXTURES / 'input.json').read_text())


def encode(**kwargs):
    return (json.dumps(dict(INPUT, **kwargs)) + '\n').encode()


def test_neutral_then_fragmented_sample_and_replay():
    session = Session()
    assert not json.loads(session.poll(0, POLL))['ready']
    session.feed(encode(axes=[0] * 4), 1)
    assert session.poll(2, POLL) is None
    assert json.loads(session.poll(50_000_000, POLL)) == dict(POLL, id=2)
    sample = encode(id=2)
    assert session.feed(sample[:6], 51_000_000) is None
    assert session.feed(sample[6:], 52_000_000)['axes'] == INPUT['axes']
    with pytest.raises(ConnectionError):
        session.feed(sample, 53_000_000)


@pytest.mark.parametrize('bad', [
    encode(), encode(axes=[True, 0, 0, 0]), encode(axes=[float('nan')] * 4),
    encode(axes=[2] * 4), encode(axes=[0] * 4, command='action:calibrate'),
    encode(axes=[0] * 4, v=2), encode(axes=[0] * 4, id=2), b'x' * 4097,
])
def test_bad_initial_input(bad):
    session = Session()
    session.poll(0, POLL)
    with pytest.raises(ValueError):
        session.feed(bad, 1)


def test_late_reply():
    session = Session()
    session.poll(0, POLL)
    with pytest.raises(ConnectionError):
        session.feed(encode(axes=[0] * 4), TIMEOUT_NS)


def test_health_poll_and_dance_selection():
    health = json.loads((FIXTURES / 'health.json').read_text())
    session = Session()
    session.poll(0, POLL)
    session.feed(encode(axes=[0] * 4), 1)
    assert json.loads(session.poll(50_000_000, health)) == dict(health, id=2)
    command = 'action:dance_rock'
    frame = session.feed(encode(id=2, axes=[0] * 4, command=command), 51_000_000)
    assert frame['command'] == command
    assert json.loads(session.poll(100_000_000, POLL)) == dict(POLL, id=3)
