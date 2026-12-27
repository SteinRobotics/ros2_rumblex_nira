"""BlueZ owns pairing and SDP. Only the configured phone may control Nira."""
import json
import re
import socket
from time import monotonic_ns

import dbus.service
from dbus.mainloop.glib import DBusGMainLoop
from gi.repository import GLib
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String
from nira_teleop.sequence_catalog import installed_catalog

from .session import Session, TIMEOUT_NS, UUID

PROFILE = 'org.bluez.Profile1'
PATH = '/com/steinrobotics/nira'


class Profile(dbus.service.Object):
    def __init__(self, bus, node, loop):
        super().__init__(bus, PATH)
        self.node = node
        self.loop = loop
        self.sock = None
        address = node.declare_parameter('phone', '').value.upper()
        if not re.fullmatch(r'(?:[0-9A-F]{2}:){5}[0-9A-F]{2}', address):
            raise ValueError('Set phone to the paired Galaxy Bluetooth address')
        self.device = '/dev_' + address.replace(':', '_')
        self.diagnostic = node.declare_parameter('diagnostic', True).value
        catalog = installed_catalog()
        available = set(catalog.captions.values()) | set(catalog.extra_sequences)
        approved = ['standup', 'laydown', 'look_left', 'look_right', 'leg_wave', 'body_roll',
                    'dance_standard', 'dance_dancing_street', 'dance_epic',
                    'dance_hot_dogs_for_breakfast', 'dance_metal', 'dance_rock',
                    'dance_excess_party', 'flying', 'bite', 'high_five',
                    'bow', 'clap', 'stomp']
        self.actions = [action for action in approved if action in available]
        self.activity = 'Unknown'
        self.state = None
        self.updated = 0
        if not self.diagnostic:
            self.publisher = node.create_publisher(String, 'android_input', 5)
            node.create_subscription(String, 'android_state', self.on_state, 1)
            qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
            node.create_subscription(String, 'movement_name', self.on_activity, qos)
        else:
            self.activity = 'DIAGNOSTIC'
            self.state = dict(modes=['combined', 'pose', 'tripod', 'ripple', 'wave', 'crawl'],
                              mode='combined', face=False, level=False, ready=True)

    def on_activity(self, msg):
        self.activity = msg.data[:80]

    def on_state(self, msg):
        self.state = json.loads(msg.data)
        self.updated = monotonic_ns()

    @dbus.service.method(PROFILE, in_signature='oha{sv}', out_signature='')
    def NewConnection(self, device, fd, properties):
        client = socket.socket(fileno=fd.take())
        if self.sock or not device.endswith(self.device) or not self.state:
            client.close()
            raise dbus.exceptions.DBusException('Unavailable', name='org.bluez.Error.Rejected')
        client.setblocking(False)
        self.sock = client
        self.session = Session()

    def close(self):
        if self.sock:
            self.sock.close()
            self.sock = None
            if not self.diagnostic and rclpy.ok():
                self.publisher.publish(String(data='stop'))

    @dbus.service.method(PROFILE, in_signature='o', out_signature='')
    def RequestDisconnection(self, device):
        if device.endswith(self.device):
            self.close()

    @dbus.service.method(PROFILE, in_signature='', out_signature='')
    def Release(self):
        self.close()
        self.loop.quit()

    def tick(self):
        if not rclpy.ok():
            self.loop.quit()
            return False
        rclpy.spin_once(self.node, timeout_sec=0)
        if not self.sock:
            return True
        try:
            now = monotonic_ns()
            if not self.diagnostic and now - self.updated >= TIMEOUT_NS:
                raise TimeoutError('brain unavailable')
            try:
                chunk = self.sock.recv(4097)
            except BlockingIOError:
                chunk = None
            if chunk is not None:
                frame = self.session.feed(chunk, now)
                if frame is not None:
                    if self.diagnostic:
                        self.preview(frame)
                    else:
                        self.publisher.publish(String(data=json.dumps(frame)))
            poll = self.session.poll(now, dict(self.state, activity=self.activity, actions=self.actions))
            if poll:
                self.sock.sendall(poll)
        except (OSError, ValueError, RecursionError) as error:
            self.node.get_logger().warning(str(error))
            self.close()
        return True

    def preview(self, frame):
        cmd = frame['command']
        if cmd.startswith('mode:'):
            self.state['mode'] = cmd[5:]
        if cmd in ('face', 'level'):
            self.state[cmd] = not self.state[cmd]
        self.node.get_logger().info(str(frame))


def main():
    DBusGMainLoop(set_as_default=True)
    rclpy.init()
    node = rclpy.create_node('nira_android')
    bus = dbus.SystemBus()
    loop = GLib.MainLoop()
    profile = Profile(bus, node, loop)
    manager = dbus.Interface(bus.get_object('org.bluez', '/org/bluez'), 'org.bluez.ProfileManager1')
    manager.RegisterProfile(PATH, UUID, dbus.Dictionary({
        'Name': 'Nira Control', 'Role': 'server', 'Channel': dbus.UInt16(17),
        'RequireAuthentication': True, 'RequireAuthorization': True,
    }, signature='sv'))
    GLib.timeout_add(5, profile.tick)
    try:
        loop.run()
    finally:
        profile.close()
        node.destroy_node()
        rclpy.try_shutdown()
