"""Read the simulated tool position using the ROS Python environment."""
import json
import sys
from time import monotonic

import rclpy
from rclpy.time import Time
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init()
    node = rclpy.create_node('drawing_starting_tool')
    try:
        buffer = Buffer()
        listener = TransformListener(buffer, node)
        deadline = monotonic() + 30
        while rclpy.ok() and monotonic() < deadline:
            if buffer.can_transform('world', 'tool0', Time()):
                transform = buffer.lookup_transform('world', 'tool0', Time())
                position = transform.transform.translation
                print(json.dumps([position.x, position.y]))
                return 0
            rclpy.spin_once(node, timeout_sec=0.2)
        print('Timed out waiting for the simulated world-to-tool0 transform.', file=sys.stderr)
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    sys.exit(main())
