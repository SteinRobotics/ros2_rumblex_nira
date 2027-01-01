#!/usr/bin/env python3
"""Read a physical controller on the ROS executor thread."""

__copyright__ = "Copyright (C) 2025 Christian Stein"
__license__ = "MIT"

import os
from pathlib import Path

os.environ['PYGAME_HIDE_SUPPORT_PROMPT'] = '1'
import pygame
import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.clock import Clock, ClockType

from nira_teleop.controller_publisher import ControllerNode


def read_axes(state, joystick, layout, now):
    for stick, (horizontal, vertical) in layout['axes'].items():
        # Physical axes are independent, including at the diagonal limits.
        state.dragged_sticks[stick] = (joystick.get_axis(horizontal), -joystick.get_axis(vertical))
    x, y = joystick.get_hat(0) if joystick.get_numhats() else (0, 0)
    for direction, active in (('left', x < 0), ('right', x > 0), ('up', y > 0), ('down', y < 0)):
        state.set_control(direction, f'dpad_{direction}', active, now)


class NodeTeleop(ControllerNode):
    def __init__(self):
        super().__init__('node_teleop')
        pygame.init()
        if not pygame.joystick.get_count():
            raise RuntimeError('No joystick detected')
        self.joystick = pygame.joystick.Joystick(0)
        self.device = self.joystick.get_instance_id()
        name = self.joystick.get_name()
        path = Path(get_package_share_directory('nira_teleop')) / 'config/nira/controllers.yaml'
        self.layout = yaml.safe_load(path.read_text()).get(name)
        if self.layout is None:
            raise RuntimeError(f'No layout for joystick {name!r}')
        self.buttons = {index: button for button, index in self.layout['buttons'].items()}
        self.get_logger().info(f'Connected to {name}')
        self.create_timer(0.1, self.poll, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def poll(self):
        events = pygame.event.get()
        if any(e.type == pygame.JOYDEVICEREMOVED and e.instance_id == self.device for e in events):
            raise RuntimeError('Joystick disconnected')
        now = self.now_seconds()
        read_axes(self.state, self.joystick, self.layout, now)
        for event in events:
            if event.type not in (pygame.JOYBUTTONDOWN, pygame.JOYBUTTONUP) or event.instance_id != self.device:
                continue
            button = self.buttons.get(event.button)
            if button:
                self.state.set_control(button, button, event.type == pygame.JOYBUTTONDOWN, now)
                # Preserve complete taps queued between polls.
                if button in self.state.short_presses:
                    self.publish_state(force=True)
        self.publish_state()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = NodeTeleop()
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            if rclpy.ok():
                node.state.reset()
                node.publish_state(force=True)
            node.destroy_node()
        pygame.quit()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
