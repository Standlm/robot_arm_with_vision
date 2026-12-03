"""Execute drawing strokes with the running simulation's MoveIt instance."""

from collections import deque
import json
from math import isclose, isfinite
from pathlib import Path
from time import monotonic

import rclpy
from action_msgs.msg import GoalStatus
from builtin_interfaces.msg import Duration
from controller_manager_msgs.srv import ListControllers
from drawing_interfaces.msg import DrawingPaths
from geometry_msgs.msg import Point, Pose, PoseStamped, Quaternion
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import (
    CollisionObject, Constraints, JointConstraint, MoveItErrorCodes, PlanningScene,
)
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import JointState
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header
from tf2_ros import Buffer, TransformListener

from .drawing_publisher import drawing_message


UR_JOINTS = {
    'shoulder_pan_joint', 'shoulder_lift_joint', 'elbow_joint',
    'wrist_1_joint', 'wrist_2_joint', 'wrist_3_joint',
}


class DrawingSubscriber(Node):
    def __init__(self):
        super().__init__('drawing_path_subscriber')
        self.drawing_z = self.declare_parameter('drawing_z', 0.0).value
        self.lift = self.declare_parameter('lift_m', 0.02).value
        tip_offset = self.declare_parameter('tip_offset_m', 0.15).value
        orientation = self.declare_parameter('tool_orientation', [1.0, 0.0, 0.0, 0.0]).value
        if not isfinite(self.drawing_z) or not isfinite(self.lift) or self.lift <= 0:
            raise ValueError('Set a finite drawing_z and a positive finite lift_m')
        if len(orientation) != 4 or not isclose(sum(v * v for v in orientation), 1.0):
            raise ValueError('Set tool_orientation to a unit XYZW quaternion')
        if not isfinite(tip_offset) or tip_offset < 0:
            raise ValueError('Set tip_offset_m to a finite, nonnegative distance')
        x, y, z, w = orientation
        self.orientation = Quaternion(x=x, y=y, z=z, w=w)
        # Rotate tool0's local +Z axis into the drawing frame. The default
        # orientation points it straight down, toward the paper.
        self.tip_offset = (
            tip_offset * 2 * (x * z + w * y),
            tip_offset * 2 * (y * z - w * x),
            tip_offset * (1 - 2 * (x * x + y * y)),
        )

        self.pending = deque()
        self.active = False
        drawing_file = self.declare_parameter('drawing_file', '').value
        self.one_shot = bool(drawing_file)
        self.plan_only = self.declare_parameter('plan_only', False).value
        self.exit_code = None
        self.startup_deadline = monotonic() + 90
        self.joint_state = None
        self.joint_state_stamp = None
        self.joint_state_received_at = None
        self.waiting_for = []
        self.controller_name = self.declare_parameter('trajectory_controller', '').value
        self.controllers = (
            self.create_client(ListControllers, '/controller_manager/list_controllers')
            if self.controller_name else None
        )
        self.controller_status = None
        self.controller_status_deadline = 0.0
        self.move_group = ActionClient(self, MoveGroup, '/move_action')
        self.execute = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.ik = self.create_client(GetPositionIK, '/compute_ik')
        self.cartesian = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.add_gazebo_floor = self.declare_parameter('add_gazebo_floor', False).value
        self.planning_scene = (
            self.create_client(ApplyPlanningScene, '/apply_planning_scene')
            if self.add_gazebo_floor else None
        )
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        if self.one_shot:
            self.tf_buffer = Buffer()
            self.tf_listener = TransformListener(self.tf_buffer, self)
            self.on_drawing(drawing_message(json.loads(Path(drawing_file).read_text())))
            if not self.pending:
                raise ValueError('Invalid drawing file')
        else:
            self.create_subscription(DrawingPaths, '/drawing_paths', self.on_drawing, qos)
            self.get_logger().info('Waiting for drawings on /drawing_paths and for MoveIt')
        self.create_subscription(
            JointState, '/joint_states', self.on_joint_state, qos_profile_sensor_data,
        )
        self.create_timer(0.1, self.start_next, clock=Clock(clock_type=ClockType.STEADY_TIME))

    def on_joint_state(self, message):
        valid_joints = {
            name for name, position in zip(message.name, message.position)
            if isfinite(position)
        }
        if UR_JOINTS <= valid_joints:
            self.joint_state = message
            self.joint_state_stamp = Time.from_msg(message.header.stamp)
            self.joint_state_received_at = monotonic()

    def joint_state_wait_reason(self):
        now = self.get_clock().now()
        stamp = self.joint_state_stamp
        if now.nanoseconds == 0:
            return 'Gazebo /clock to start'
        if stamp is None:
            return 'all six UR3e positions on /joint_states'
        if monotonic() - self.joint_state_received_at > 1.0:
            return 'fresh /joint_states from the active joint state broadcaster'
        if stamp.nanoseconds == 0:
            return 'nonzero timestamps on /joint_states'
        # Gazebo clock and joint states arrive on separate topics, so the latest
        # joint state can be slightly ahead of the clock seen by this node.
        age = (now - stamp).nanoseconds
        if not -100_000_000 <= age <= 1_000_000_000:
            return '/joint_states timestamps aligned with the ROS clock'
        return None

    def on_drawing(self, message):
        if not message.header.frame_id or not message.strokes or any(
            not stroke.points or any(
                not (isfinite(point.x) and isfinite(point.y)) for point in stroke.points
            )
            for stroke in message.strokes
        ):
            self.get_logger().error('Drawing needs a frame and nonempty strokes with finite coordinates')
            return
        self.pending.append(message)
        self.get_logger().info(f'Queued drawing in {message.header.frame_id}')

    def controller_ready(self):
        if self.controller_status is not None and not self.controller_status.done():
            if monotonic() < self.controller_status_deadline:
                return False
            self.controllers.remove_pending_request(self.controller_status)
            self.controller_status = None
        if not self.controllers.service_is_ready():
            return False
        if self.controller_status is None:
            self.controller_status = self.controllers.call_async(ListControllers.Request())
            self.controller_status_deadline = monotonic() + 2.0
            return False
        status = self.controller_status
        self.controller_status = None
        response = status.result()
        return any(
            controller.name == self.controller_name and controller.state == 'active'
            for controller in response.controller
        )

    def start_next(self):
        if self.active or not self.pending:
            return
        missing = []
        if self.one_shot:
            frame = self.pending[0].header.frame_id
            if not self.tf_buffer.can_transform('base_link', frame, Time()):
                missing.append(f'TF from base_link to {frame}')
        joint_state_wait = self.joint_state_wait_reason()
        if joint_state_wait is not None:
            missing.append(joint_state_wait)
        if not self.cartesian.service_is_ready():
            missing.append('/compute_cartesian_path service')
        if not self.ik.service_is_ready():
            missing.append('/compute_ik service')
        if not self.move_group.server_is_ready():
            missing.append('/move_action action')
        if not self.execute.server_is_ready():
            missing.append('/execute_trajectory action')
        if self.planning_scene is not None and not self.planning_scene.service_is_ready():
            missing.append('/apply_planning_scene service')
        if self.controllers is not None and not self.controller_ready():
            missing.append(f'active {self.controller_name}')

        if missing:
            if missing != self.waiting_for:
                self.get_logger().info(f'Drawing queued. Waiting for {", ".join(missing)}')
                self.waiting_for = missing
            if self.one_shot and monotonic() >= self.startup_deadline:
                self.get_logger().error(f'Timed out waiting for {", ".join(missing)}')
                self.exit_code = 1
            return
        self.waiting_for = []
        self.active = True
        self.get_logger().info('Motion prerequisites ready. Starting drawing.')
        # Run outside the timer's callback group so service/action callbacks can run.
        self.executor.create_task(self.draw, self.pending.popleft())

    async def draw(self, drawing):
        # Drawing coordinates refer to a fixed plane. Use its latest TF even if
        # the vision publisher stamps messages with a wall clock.
        header = Header(frame_id=drawing.header.frame_id)
        try:
            if self.planning_scene is not None:
                await self.apply_gazebo_floor()
            if self.plan_only:
                pose = self.tool_pose(drawing.strokes[0].points[0], pen_down=False)
                goal = await self.approach_goal(header, pose)
                goal.planning_options.plan_only = True
                await self.run_action(self.move_group, goal, 'Pen-up preflight')
                self.get_logger().info('Planned the first pen-up approach successfully')
                self.exit_code = 0
                return
            for index, stroke in enumerate(drawing.strokes, start=1):
                try:
                    await self.draw_stroke(header, stroke, first_stroke=index == 1)
                except RuntimeError as error:
                    raise RuntimeError(f'Stroke {index}: {error}') from error
            self.get_logger().info(f'Executed drawing with {len(drawing.strokes)} strokes')
            self.exit_code = 0
        except Exception as error:
            self.get_logger().error(f'Drawing failed: {error}')
            self.exit_code = 1
        finally:
            self.active = False

    async def apply_gazebo_floor(self):
        # Leave 1 mm below world Z=0 so the fixed robot base can rest on the floor.
        floor = CollisionObject(
            header=Header(frame_id='world'),
            id='gazebo_floor',
            primitives=[SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[5.0, 5.0, 0.1])],
            primitive_poses=[Pose(position=Point(z=-0.051), orientation=Quaternion(w=1.0))],
            operation=CollisionObject.ADD,
        )
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.world.collision_objects = [floor]
        result = await self.planning_scene.call_async(ApplyPlanningScene.Request(scene=scene))
        if not result.success:
            raise RuntimeError('MoveIt rejected the Gazebo floor collision object')

    def tool_pose(self, point, *, pen_down):
        tip_z = self.drawing_z if pen_down else self.drawing_z + self.lift
        offset_x, offset_y, offset_z = self.tip_offset
        return Pose(
            position=Point(x=point.x - offset_x, y=point.y - offset_y, z=tip_z - offset_z),
            orientation=self.orientation,
        )

    async def draw_stroke(self, header, stroke, *, first_stroke):
        pen_up_start = self.tool_pose(stroke.points[0], pen_down=False)
        if first_stroke:
            goal = await self.approach_goal(header, pen_up_start)
            await self.run_action(self.move_group, goal, 'Pen-up approach')

        # Each completed stroke leaves the tip raised. Transfer to the next
        # stroke at that height, then lower, trace, and lift in one checked path.
        waypoints = [] if first_stroke else [pen_up_start]
        waypoints.extend(self.tool_pose(point, pen_down=True) for point in stroke.points)
        waypoints.append(self.tool_pose(stroke.points[-1], pen_down=False))
        request = GetCartesianPath.Request(
            header=header, group_name='ur_manipulator', link_name='tool0',
            waypoints=waypoints, max_step=0.005, avoid_collisions=True,
            max_velocity_scaling_factor=0.15, max_acceleration_scaling_factor=0.15,
        )
        request.start_state.is_diff = True
        response = await self.cartesian.call_async(request)
        if response.error_code.val != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'Cartesian planning returned MoveIt error {response.error_code.val}')
        if response.fraction < 1.0 or not response.solution.joint_trajectory.points:
            raise RuntimeError(f'Incomplete Cartesian path ({response.fraction:.1%})')
        goal = ExecuteTrajectory.Goal(trajectory=response.solution)
        await self.run_action(self.execute, goal, 'Stroke execution')

    async def approach_goal(self, header, pose):
        joint_state_wait = self.joint_state_wait_reason()
        if joint_state_wait is not None:
            raise RuntimeError(f'Pen-up IK requires {joint_state_wait}')
        position = pose.position
        target = (f'tool0 at ({position.x:.3f}, {position.y:.3f}, {position.z:.3f}) m '
                  f'in {header.frame_id}')
        self.get_logger().info(f'Planning pen-up approach to {target}')
        request = GetPositionIK.Request()
        request.ik_request.group_name = 'ur_manipulator'
        request.ik_request.ik_link_name = 'tool0'
        request.ik_request.robot_state.joint_state = self.joint_state
        request.ik_request.robot_state.is_diff = True
        request.ik_request.pose_stamped = PoseStamped(header=header, pose=pose)
        request.ik_request.avoid_collisions = True
        request.ik_request.timeout = Duration(sec=1)
        response = await self.ik.call_async(request)
        code = response.error_code.val
        if code == MoveItErrorCodes.NO_IK_SOLUTION:
            # This diagnostic result must never reach the motion planner.
            request.ik_request.avoid_collisions = False
            diagnostic = await self.ik.call_async(request)
            diagnostic_code = diagnostic.error_code.val
            if diagnostic_code == MoveItErrorCodes.SUCCESS:
                detail = (
                    'IK found a pose when queried without collision checking. '
                    'Inspect self-collision and nearby objects in the MoveIt planning scene.'
                )
            elif diagnostic_code == MoveItErrorCodes.NO_IK_SOLUTION:
                detail = (
                    'IK also failed without collision checking. '
                    'Check drawing_plane relative to base_link, tool orientation, and reach.'
                )
            else:
                detail = f'The diagnostic IK query returned MoveIt error {diagnostic_code}.'
            raise RuntimeError(f'No collision-checked IK solution found for {target}. {detail}')
        if code != MoveItErrorCodes.SUCCESS:
            if code == MoveItErrorCodes.FRAME_TRANSFORM_FAILURE:
                raise RuntimeError(
                    f'MoveIt could not transform the target {target}. '
                    'Check that MoveIt can see the paper TF publisher in its ROS domain.'
                )
            raise RuntimeError(f'Pen-up IK failed for {target} (MoveIt error {code})')

        solution = response.solution.joint_state
        positions = dict(zip(solution.name, solution.position))
        if not all(name in positions and isfinite(positions[name]) for name in UR_JOINTS):
            raise RuntimeError('Pen-up IK returned an incomplete or invalid arm state')
        goal = MoveGroup.Goal()
        goal.request.group_name = 'ur_manipulator'
        goal.request.start_state.is_diff = True
        goal.request.goal_constraints = [
            Constraints(joint_constraints=[
                JointConstraint(
                    joint_name=name, position=positions[name], weight=1.0,
                    tolerance_above=0.0001, tolerance_below=0.0001,
                )
                for name in sorted(UR_JOINTS)
            ])
        ]
        goal.request.allowed_planning_time = 5.0
        goal.request.num_planning_attempts = 3
        goal.request.max_velocity_scaling_factor = 0.15
        goal.request.max_acceleration_scaling_factor = 0.15
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        return goal

    async def run_action(self, client, goal, operation):
        handle = await client.send_goal_async(goal)
        if not handle.accepted:
            raise RuntimeError(f'{operation} goal rejected')
        result = await handle.get_result_async()
        code = result.result.error_code.val
        if result.status != GoalStatus.STATUS_SUCCEEDED or code != MoveItErrorCodes.SUCCESS:
            raise RuntimeError(f'{operation} failed (action status {result.status}, MoveIt error {code})')


def main(args=None):
    rclpy.init(args=args)
    executor = SingleThreadedExecutor()
    try:
        node = DrawingSubscriber()
        executor.add_node(node)
        try:
            if node.one_shot:
                while rclpy.ok() and node.exit_code is None:
                    executor.spin_once(timeout_sec=0.2)
                return node.exit_code
            executor.spin()
        finally:
            executor.shutdown()
            node.destroy_node()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
