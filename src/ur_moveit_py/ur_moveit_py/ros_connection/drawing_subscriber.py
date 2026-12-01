"""Solve drawing waypoints sequentially with the UR5e MoveIt IK service."""

from collections import deque
from math import isfinite, isclose
from time import monotonic

import rclpy
from drawing_interfaces.msg import DrawingPaths
from moveit_msgs.msg import MoveItErrorCodes, RobotState
from moveit_msgs.srv import GetPositionIK
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import JointState


class DrawingSubscriber(Node):
    def __init__(self):
        super().__init__('drawing_path_subscriber')
        drawing_qos = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.drawing_z = self.declare_parameter('drawing_z', 0.0).value
        self.tool_orientation = self.declare_parameter(
            'tool_orientation', [0.0, 0.0, 0.0, 1.0]
        ).value
        if not isfinite(self.drawing_z) or len(self.tool_orientation) != 4 or not isclose(
            sum(value * value for value in self.tool_orientation), 1.0, abs_tol=1e-6
        ):
            raise ValueError('Set a finite drawing_z and a unit tool_orientation quaternion in XYZW order')

        self.pending_drawings = deque()
        self.solved_drawings = deque()
        self.active_drawing = None
        self.ik_response = None
        self.response_deadline = 0.0
        self.latest_joint_state = None
        self.ik_client = self.create_client(GetPositionIK, '/compute_ik')
        self.create_subscription(DrawingPaths, '/drawing_paths', self.on_drawing, drawing_qos)
        self.create_subscription(JointState, '/joint_states', self.on_joint_state, qos_profile_sensor_data)
        self.create_timer(0.01, self.process_queue)
        self.get_logger().info('Waiting for drawings, joint feedback, and MoveIt /compute_ik')

    def on_joint_state(self, message):
        if not message.name or len(message.name) != len(message.position):
            return
        first_sample = self.latest_joint_state is None
        self.latest_joint_state = message
        if first_sample:
            self.get_logger().info(f'Received joint feedback for {len(message.name)} joints')

    def on_drawing(self, message):
        if not message.header.frame_id or not message.strokes or any(
            not stroke.points or any(
                not (isfinite(point.x) and isfinite(point.y)) for point in stroke.points
            )
            for stroke in message.strokes
        ):
            self.get_logger().error('Drawing needs a frame and nonempty strokes with finite coordinates')
            return
        self.pending_drawings.append(message)
        self.get_logger().info(f'Queued drawing in frame {message.header.frame_id!r}')

    def process_queue(self):
        if self.active_drawing is None:
            if not self.pending_drawings or self.latest_joint_state is None or not self.ik_client.service_is_ready():
                return
            drawing = self.pending_drawings.popleft()
            self.active_drawing = self.solve_drawing(drawing)

        response = None
        try:
            if self.ik_response is not None:
                if not self.ik_response.done():
                    if monotonic() < self.response_deadline:
                        return
                    self.ik_response.cancel()
                    raise TimeoutError('MoveIt did not return an IK response within 5 seconds')
                response = self.ik_response.result()

            request = self.active_drawing.send(response)
            self.ik_response = self.ik_client.call_async(request)
            self.response_deadline = monotonic() + 5.0
            return
        except StopIteration as completed:
            self.solved_drawings.append(completed.value)
            self.get_logger().info(f'Stored joint solutions for {len(completed.value[1])} strokes')
        except Exception as error:
            self.get_logger().error(f'Drawing IK failed: {error}')

        self.active_drawing.close()
        self.active_drawing = None
        self.ik_response = None

    def solve_drawing(self, drawing):
        seed = RobotState(joint_state=self.latest_joint_state, is_diff=True)
        solved_strokes = []
        for stroke_index, stroke in enumerate(drawing.strokes, start=1):
            solved_points = []
            for point_index, point in enumerate(stroke.points, start=1):
                request = GetPositionIK.Request()
                ik = request.ik_request
                ik.group_name = 'ur_manipulator'
                ik.ik_link_name = 'tool0'
                ik.robot_state = seed
                ik.avoid_collisions = True
                ik.timeout.sec = 1

                target = ik.pose_stamped
                target.header.frame_id = drawing.header.frame_id
                target.pose.position.x = point.x
                target.pose.position.y = point.y
                target.pose.position.z = self.drawing_z
                orientation = target.pose.orientation
                orientation.x, orientation.y, orientation.z, orientation.w = self.tool_orientation

                response = yield request
                if response.error_code.val != MoveItErrorCodes.SUCCESS:
                    raise RuntimeError(
                        f'stroke {stroke_index}, point {point_index}, MoveIt error {response.error_code.val}'
                    )
                seed = response.solution
                solved_points.append(seed.joint_state)
            solved_strokes.append(tuple(solved_points))
        return drawing.header, tuple(solved_strokes)


def main(args=None):
    rclpy.init(args=args)
    try:
        node = DrawingSubscriber()
        try:
            rclpy.spin(node)
        finally:
            node.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
