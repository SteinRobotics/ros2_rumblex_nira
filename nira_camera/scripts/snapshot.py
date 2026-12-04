#!/usr/bin/env python3
"""Save one frame received after a snapshot request."""
from pathlib import Path
from tempfile import NamedTemporaryFile
from uuid import uuid4

import cv2
from cv_bridge import CvBridge, CvBridgeError
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.wait_for_message import wait_for_message
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger


class Snapshot(Node):
    def __init__(self):
        super().__init__('camera_snapshot')
        self.declare_parameter('snapshot_dir', str(Path.home() / 'Pictures' / 'Nira'))
        self.bridge = CvBridge()
        self.create_service(Trigger, 'camera/snapshot', self.capture)

    def capture(self, request, response):
        ok, frame = wait_for_message(
            Image, self, 'camera/image_raw', qos_profile=qos_profile_sensor_data, time_to_wait=2.0
        )
        if not ok:
            response.message = 'No new camera frame within two seconds'
            return response
        try:
            image = self.bridge.imgmsg_to_cv2(frame, desired_encoding='bgr8')
            encoded, data = cv2.imencode('.jpg', image)
            if not encoded:
                raise ValueError('JPEG encoding failed')
            directory = Path(self.get_parameter('snapshot_dir').value).expanduser()
            directory.mkdir(parents=True, exist_ok=True)
            target = directory / f'nira-{uuid4().hex}.jpg'
            with NamedTemporaryFile(dir=directory, delete=False) as pending:
                temporary = Path(pending.name)
                try:
                    pending.write(data.tobytes())
                    pending.close()
                    temporary.replace(target)
                finally:
                    temporary.unlink(missing_ok=True)
            response.message = str(target)
            response.success = True
        except (OSError, ValueError, CvBridgeError, cv2.error) as error:
            response.message = str(error)
        return response


def main():
    with rclpy.init():
        node = Snapshot()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()


if __name__ == '__main__':
    main()
