"""Publish one ROS 2 message per drawing."""
from contextlib import contextmanager
from time import monotonic, sleep

import rclpy
from drawing_interfaces.msg import DrawingPaths, Point2D, Stroke
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

TOPIC = '/drawing_paths'


@contextmanager
def drawing_publisher():
    rclpy.init(args=[])
    try:
        node = rclpy.create_node('drawing_path_publisher')
        try:
            qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
            publisher = node.create_publisher(DrawingPaths, TOPIC, qos)

            def publish(payload, *, wait_for_subscriber=False):
                message = DrawingPaths(strokes=[
                    Stroke(points=[Point2D(x=float(x), y=float(y)) for x, y, _ in points])
                    for points in payload['strokes']
                ])
                message.header.frame_id = payload['frame_id']
                message.header.stamp = node.get_clock().now().to_msg()

                if wait_for_subscriber:
                    deadline = monotonic() + 10.0
                    while publisher.get_subscription_count() == 0:
                        if monotonic() >= deadline:
                            raise TimeoutError(f'No subscriber discovered on {TOPIC} within 10 seconds.')
                        sleep(0.05)

                publisher.publish(message)
                if wait_for_subscriber and not publisher.wait_for_all_acked(Duration(seconds=5)):
                    raise TimeoutError(f'Publishing to {TOPIC} timed out waiting for acknowledgment.')
                node.get_logger().info(f'Published {len(message.strokes)} strokes to {TOPIC}')

            yield publish
        finally:
            node.destroy_node()
    finally:
        rclpy.try_shutdown()
