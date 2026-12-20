"""Stop-and-wait polling. Never forward a response older than its Pi poll."""
import json

UUID = 'b5988d98-4a05-4d60-9762-4c670b59aeb2'
TIMEOUT_NS = 250_000_000


class Session:
    def __init__(self):
        self.counter = 0
        self.pending = False
        self.buffer = bytearray()
        self.sent = 0
        self.centered = False

    def poll(self, now, status):
        if self.pending:
            if now - self.sent >= TIMEOUT_NS:
                raise TimeoutError('stale controller')
            return None
        if self.counter and now - self.sent < 50_000_000:
            return None
        self.sent = now
        self.counter += 1
        self.pending = True
        self.commands = {'', 'face', 'level'}
        self.commands.update('action:' + item for item in status['actions'])
        self.commands.update('mode:' + item for item in status['modes'])
        self.ready = self.centered and status['ready']
        return (json.dumps(dict(status, ready=self.ready, v=1, id=self.counter)) + '\n').encode()

    def feed(self, chunk, now):
        if not chunk or not self.pending or now - self.sent >= TIMEOUT_NS:
            raise ConnectionError('unexpected or late response')
        self.buffer.extend(chunk)
        if len(self.buffer) > 4096:
            raise ValueError('oversized response')
        if b'\n' not in self.buffer:
            return None
        data = json.loads(self.buffer.decode('utf-8'))
        self.buffer.clear()
        if not isinstance(data, dict) or type(data.get('id')) is not int or data['id'] != self.counter:
            raise ValueError('unexpected id')
        axes, command = data.get('axes'), data.get('command')
        if (type(data.get('v')) is not int or data['v'] != 1
                or not isinstance(axes, list) or len(axes) != 4
                or not all(type(a) in (float, int) and -1 <= a <= 1 for a in axes)
                or not isinstance(command, str) or command not in self.commands
                or (command and any(axes)) or (not self.ready and (command or any(axes)))):
            raise ValueError('invalid input')
        self.pending = False
        self.centered = True
        return dict(poll_ns=self.sent, axes=axes, command=command)
