
#!/usr/bin/env python3

import time
import json
import os
import rclpy
import numpy as np

from collections import deque
from pathlib import Path
from rclpy.node import Node
from rclpy.logging import get_logger
from moveit.planning import MoveItPy
from geometry_msgs.msg import Quaternion
from std_msgs.msg import String

from ur_moveit_py.drawing_to_poses import DrawingToPoses

# Receive drawings from the computer vision program
class DrawingReceiver(Node):

    def __init__(self):
        super().__init__("drawing_receiver")

        self.drawings = deque()

        self.subscription = self.create_subscription(
            String,
            "/drawing/paths",
            self.receive_drawing,
            10
        )

        self.status = self.create_publisher(
            String,
            "/drawing/status",
            10
        )

    def receive_drawing(self, msg):
        try:
            drawing = json.loads(msg.data)

            if drawing["frame_id"] != "drawing_plane":
                raise ValueError("Incorrect drawing frame")

            if drawing["units"] != "meters":
                raise ValueError("Incorrect units")

            if not drawing["waypoints"]:
                raise ValueError("Empty drawing")

            self.drawings.append(drawing)

            self.get_logger().info(
                f"Received {len(drawing['waypoints'])} waypoints"
            )

        except (ValueError, KeyError, TypeError) as error:
            self.get_logger().error(str(error))

    def publish_status(self, status):
        msg = String()
        msg.data = status
        self.status.publish(msg)


# Convert and process each waypoint sequentially
def draw_waypoints(ur3e, arm, converter, drawing, logger):

    poses = converter.convert_waypoints(
        drawing["waypoints"]
    )

    for index, item in enumerate(poses):

        pose_goal = item["pose"]

        logger.info(
            f"Waypoint {index + 1}/{len(poses)} | "
            f"Stroke {item['stroke_id']} | "
            f"Pen down: {item['pen_down']}"
        )

        arm.set_start_state_to_current_state()

        arm.set_goal_state(
            pose_stamped_msg=pose_goal,
            pose_link="tool0"
        )

        plan = arm.plan()

        if not plan:
            logger.error(
                f"Planning failed at waypoint {index + 1}"
            )
            return False

        # Initially test planning without execution.
        # Enable simulated execution only after verification.
        #
        # ur3e.execute(
        #     plan.trajectory,
        #     controllers=[
        #         "scaled_joint_trajectory_controller"
        #     ]
        # )

    return True


def main(args=None):

    rclpy.init(args=args)

    logger = get_logger("ur_moveit_py_test")
    logger.info("Initializing MoveItPy Node...")

    ur3e = MoveItPy(
        node_name="ur3e_moveit_py_node"
    )

    time.sleep(2.0)

    arm = ur3e.get_planning_component(
        "ur_manipulator"
    )

    # Preserve the approximate orientation from
    # your original move_arm.py and normalize it.
    q = np.array([-0.09, 0.99, 0.07, 0.02])
    q = q / np.linalg.norm(q)

    orientation = Quaternion(
        x=float(q[0]),
        y=float(q[1]),
        z=float(q[2]),
        w=float(q[3])
    )

    project_root = Path(os.environ.get("PIXI_PROJECT_ROOT") or Path.cwd())
    with (project_root / "board_calibration.json").open() as f:
        calibration = json.load(f)

    converter = DrawingToPoses(
        origin=calibration["origin"],
        right=calibration["right"],
        up=calibration["up"],
        normal=calibration["normal"],
        orientation=orientation
    )
    receiver = DrawingReceiver()

    logger.info("Waiting for drawings...")

    try:
        while rclpy.ok():

            rclpy.spin_once(
                receiver,
                timeout_sec=0.1
            )

            if not receiver.drawings:
                continue

            drawing = receiver.drawings.popleft()

            receiver.publish_status("processing")

            success = draw_waypoints(
                ur3e,
                arm,
                converter,
                drawing,
                logger
            )

            if success:
                logger.info("Drawing planning complete!")
                receiver.publish_status("planning_success")
            else:
                logger.error("Drawing planning failed!")
                receiver.publish_status("failed")
                break

    except KeyboardInterrupt:
        pass

    finally:
        receiver.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

