"""Ask Nav2 to explore reachable frontiers until a fixed map goal is known."""

import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import ComputePathToPose, NavigateToPose
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.action import ActionClient
from rclpy.duration import Duration
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

from amr_practice.frontier import Grid, frontier_candidates


def yaw_of(rotation):
    return math.atan2(
        2 * (rotation.w * rotation.z + rotation.x * rotation.y),
        1 - 2 * (rotation.y ** 2 + rotation.z ** 2),
    )


class GoalExplorer(Node):
    def __init__(self):
        super().__init__('goal_explorer')
        self.declare_parameter('goal_x', float('nan'))
        self.declare_parameter('goal_y', float('nan'))
        self.declare_parameter('max_frontiers', 20)
        self.declare_parameter('navigation_timeout_sec', 50.0)
        self.target = (self.get_parameter('goal_x').value, self.get_parameter('goal_y').value)
        self.max_frontiers = self.get_parameter('max_frontiers').value
        self.nav_timeout = self.get_parameter('navigation_timeout_sec').value
        if not all(map(math.isfinite, self.target)):
            raise ValueError('Set finite goal_x and goal_y coordinates in metres.')
        if self.max_frontiers < 1 or not math.isfinite(self.nav_timeout) or self.nav_timeout <= 0:
            raise ValueError('max_frontiers and navigation_timeout_sec must be positive.')
        self.grid = None
        self.revision = 0
        self.map_stamp = None
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.subscription = self.create_subscription(OccupancyGrid, '/map', self.on_map, qos)
        self.transforms = Buffer()
        self.listener = TransformListener(self.transforms, self)
        self.planner = ActionClient(self, ComputePathToPose, '/compute_path_to_pose')
        self.navigator = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.active = None
        self.pending = None

    def on_map(self, message):
        if message.header.frame_id != 'map':
            return
        info = message.info
        try:
            grid = Grid(info.width, info.height, info.resolution,
                        (info.origin.position.x, info.origin.position.y),
                        message.data, yaw_of(info.origin.orientation))
        except ValueError:
            return
        self.grid = grid
        self.map_stamp = time.monotonic()
        self.revision += 1

    def robot_position(self):
        try:
            transform = self.transforms.lookup_transform('map', 'base_link', Time())
        except TransformException:
            return None
        if self.get_parameter('use_sim_time').value:
            age = self.get_clock().now() - Time.from_msg(
                transform.header.stamp, clock_type=self.get_clock().clock_type)
            if age > Duration(seconds=2):
                return None
        point = transform.transform.translation
        return point.x, point.y

    def wait_for(self, condition, seconds):
        deadline = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < deadline:
            if condition():
                return True
            rclpy.spin_once(self, timeout_sec=0.10)
        return bool(condition())

    def pose(self, point, robot):
        pose = PoseStamped()
        pose.header.frame_id = 'map'
        pose.header.stamp = self.get_clock().now().to_msg()
        pose.pose.position.x, pose.pose.position.y = point
        angle = math.atan2(point[1] - robot[1], point[0] - robot[0])
        pose.pose.orientation.z = math.sin(angle / 2)
        pose.pose.orientation.w = math.cos(angle / 2)
        return pose

    def cancel_active(self):
        if self.active is None and self.pending is not None:
            if self.wait_for(self.pending.done, 4):
                self.active = self.pending.result()
                self.pending = None
            else:
                self.get_logger().error('Could not confirm whether Nav2 accepted the request.')
        if self.active is not None and self.active.accepted:
            result = self.active.get_result_async()
            cancel = self.active.cancel_goal_async()
            if not self.wait_for(lambda: cancel.done() and result.done(), 5):
                self.get_logger().error('Nav2 did not confirm cancellation in time.')
        self.active = None

    def action_result(self, client, goal, seconds):
        pending = client.send_goal_async(goal)
        self.pending = pending
        if not self.wait_for(pending.done, 4):
            raise RuntimeError('Nav2 did not acknowledge the action request.')
        handle = pending.result()
        self.pending = None
        if not handle.accepted:
            return None
        self.active = handle
        result = handle.get_result_async()
        if not self.wait_for(result.done, seconds):
            raise RuntimeError('Nav2 action timed out; cancelling the current goal.')
        self.active = None
        outcome = result.result()
        return outcome.result if outcome.status == GoalStatus.STATUS_SUCCEEDED else None

    def plan(self, point, robot):
        if not self.grid.free(self.grid.cell(point)):
            return False
        goal = ComputePathToPose.Goal()
        goal.goal = self.pose(point, robot)
        result = self.action_result(self.planner, goal, 8)
        if result is None or result.error_code != 0:
            return False
        path = [(p.pose.position.x, p.pose.position.y) for p in result.path.poses]
        # A planner may accept a nearby substitute instead of the requested endpoint.
        end_tolerance = max(self.grid.resolution * 2, 0.12)
        return (bool(path)
                and math.hypot(path[-1][0] - point[0], path[-1][1] - point[1]) <= end_tolerance
                and self.grid.path_is_known([robot, *path, point]))

    def explore(self):
        if not self.wait_for(
            lambda: self.grid is not None and self.robot_position() is not None
            and self.planner.server_is_ready() and self.navigator.server_is_ready(), 20,
        ):
            raise RuntimeError('Need a SLAM map, map→base_link, and active Nav2 actions.')
        target_cell = self.grid.cell(self.target)
        if not self.grid.contains(target_cell):
            state = 'outside the mapped bounds'
        elif self.grid.value(target_cell) == -1:
            state = 'unknown'
        elif self.grid.free(target_cell):
            state = 'observed free'
        else:
            state = 'occupied or uncertain'
        self.get_logger().info(f'Initial target state: {state}')
        visited = []
        # Check the final goal one last time after exploring the last allowed frontier.
        for step in range(self.max_frontiers + 1):
            robot = self.robot_position()
            if robot is None or time.monotonic() - self.map_stamp > 15:
                raise RuntimeError('Localization or map is stale.')
            if self.plan(self.target, robot):
                self.get_logger().info(f'Final goal is now reachable: {self.target}')
                goal = NavigateToPose.Goal()
                goal.pose = self.pose(self.target, robot)
                result = self.action_result(self.navigator, goal, self.nav_timeout)
                if result is not None and result.error_code == 0:
                    self.get_logger().info('Arrived at the final goal.')
                    return True
                self.get_logger().warning('Navigation to the final goal failed; checking frontiers.')
            if step == self.max_frontiers:
                break
            candidates = frontier_candidates(self.grid, robot, self.target, visited)
            moved = False
            for candidate in candidates:
                visited.append(candidate)
                robot = self.robot_position()
                if robot is None:
                    raise RuntimeError('Lost localization during exploration.')
                if not self.plan(candidate, robot):
                    continue
                self.get_logger().info(
                    f'Frontier {step + 1}: ({candidate[0]:.2f}, {candidate[1]:.2f})')
                goal = NavigateToPose.Goal()
                goal.pose = self.pose(candidate, robot)
                result = self.action_result(self.navigator, goal, self.nav_timeout)
                if result is not None and result.error_code == 0:
                    moved = True
                    break
            if not moved:
                self.get_logger().error('No reachable unvisited frontier remains.')
                return False
            revision = self.revision
            if not self.wait_for(lambda: self.revision > revision, 12):
                raise RuntimeError('SLAM did not publish an updated map after the intermediate goal.')
        self.get_logger().error('Exploration limit reached before the final goal.')
        return False


def main():
    # Catch Ctrl+C before tearing down ROS so a running goal can be cancelled first.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = GoalExplorer()
        return 0 if node.explore() else 1
    except KeyboardInterrupt:
        return 130
    except (RuntimeError, ValueError, ExternalShutdownException) as error:
        print(f'Exploration stopped: {error}')
        return 1
    finally:
        if node is not None:
            try:
                node.cancel_active()
            finally:
                node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    raise SystemExit(main())
