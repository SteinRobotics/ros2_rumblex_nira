"""Exercise the camera service with a ROS image publisher in place of hardware."""
import importlib.util
from pathlib import Path
from threading import Event, Thread

import cv2
import numpy as np
import rclpy
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from std_srvs.srv import Trigger

spec = importlib.util.spec_from_file_location('snapshot', Path(__file__).resolve().parents[1] / 'scripts/snapshot.py')
snapshot = importlib.util.module_from_spec(spec)
spec.loader.exec_module(snapshot)


def test_save_next_frame_and_report_errors(tmp_path):
    with rclpy.init():
        node = snapshot.Snapshot()
        client_node = Node('snapshot_test_client')
        server_executor = SingleThreadedExecutor()
        server_executor.add_node(node)
        server = Thread(target=server_executor.spin)
        server.start()
        client = client_node.create_client(Trigger, 'camera/snapshot')
        publisher = client_node.create_publisher(Image, 'camera/image_raw', qos_profile_sensor_data)
        node.set_parameters([rclpy.Parameter('snapshot_dir', value=str(tmp_path))])
        frame = node.bridge.cv2_to_imgmsg(np.full((6, 8, 3), 85, np.uint8), 'bgr8')
        stop = Event()

        def feed_camera():
            while not stop.wait(0.03):
                publisher.publish(frame)

        worker = Thread(target=feed_camera)
        worker.start()
        try:
            assert client.wait_for_service(timeout_sec=2)

            def capture():
                future = client.call_async(Trigger.Request())
                rclpy.spin_until_future_complete(client_node, future, timeout_sec=4)
                assert future.done()
                return future.result()

            replies = [capture(), capture()]
            assert all(reply.success for reply in replies)
            assert replies[0].message != replies[1].message
            for reply in replies:
                image = cv2.imread(reply.message)
                assert image.shape == (6, 8, 3)
                assert image[0, 0].tolist() == [85, 85, 85]
            node.set_parameters([rclpy.Parameter('snapshot_dir', value=replies[0].message)])
            assert not capture().success
            stop.set()
            worker.join()
            missing = capture()
            assert not missing.success
            assert 'No new camera frame' in missing.message
            assert len(list(tmp_path.iterdir())) == 2
        finally:
            stop.set()
            worker.join()
            server_executor.shutdown()
            server.join()
            client_node.destroy_node()
            node.destroy_node()
