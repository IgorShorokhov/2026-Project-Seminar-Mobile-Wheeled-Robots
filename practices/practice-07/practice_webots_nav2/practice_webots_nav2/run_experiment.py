import json
import math
import os

import rclpy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, TwistStamped
from lifecycle_msgs.msg import State
from lifecycle_msgs.srv import GetState
from nav2_msgs.action import NavigateThroughPoses
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from std_msgs.msg import Bool
from tf2_ros import Buffer, TransformException, TransformListener


WAYPOINTS = [
    (3.85, 2.00), (3.75, 2.375), (3.475, 2.65), (3.10, 2.75), (2.00, 2.40),
    (-1.00, 2.45), (-1.90, 2.35), (-2.45, 1.90), (-2.65, 1.20), (-2.65, -1.30),
    (-2.40, -2.00), (-1.90, -2.35), (-1.00, -2.40), (2.00, -2.40), (3.10, -2.75),
    (3.475, -2.65), (3.75, -2.375), (3.85, -2.00), (3.85, -0.60), (3.25, 0.00),
]

REACH_RADIUS = 0.35
DEFAULT_TIME_LIMIT = 360.0


class RunExperiment(Node):
    def __init__(self):
        super().__init__('run_experiment')
        self.declare_parameter('run_name', 'test')
        self.declare_parameter('output_dir', 'results')
        self.declare_parameter('time_limit', DEFAULT_TIME_LIMIT)

        self.run_name = str(self.get_parameter('run_name').value)
        self.output_dir = str(self.get_parameter('output_dir').value)
        self.time_limit = float(self.get_parameter('time_limit').value)

        self.sim_time = None
        self.start_time = None
        self.collision_detected = False
        self.collision_times = []
        self.finished = False
        self.goal_handle = None
        self.cancel_sent = False

        self.times = []
        self.gt_x = []
        self.gt_y = []
        self.reach_times = [None] * len(WAYPOINTS)
        self.next_wp = 0
        self.cmd_times = []

        self.create_subscription(Clock, '/clock', self.on_clock, 10)
        self.create_subscription(Bool, '/collision', self.on_collision, 10)
        self.create_subscription(TwistStamped, '/cmd_vel', self.on_cmd, 50)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.nav_client = ActionClient(self, NavigateThroughPoses, '/navigate_through_poses')
        self.bt_state_client = self.create_client(GetState, '/bt_navigator/get_state')
        self.amcl_state_client = self.create_client(GetState, '/amcl/get_state')

    def on_clock(self, msg):
        self.sim_time = msg.clock.sec + msg.clock.nanosec * 1e-9
        if self.start_time is not None and not self.finished:
            self.record_step()

    def on_cmd(self, msg):
        if self.start_time is not None and not self.finished and self.sim_time is not None:
            stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
            t = stamp if stamp > 0.0 else self.sim_time
            self.cmd_times.append(t - self.start_time)

    def on_collision(self, msg):
        if self.start_time is not None and not self.finished and msg.data:
            if not self.collision_detected:
                self.get_logger().warn('Collision detected!')
            self.collision_detected = True
            if self.sim_time is not None:
                self.collision_times.append(self.sim_time - self.start_time)

    def get_pose_xy(self, target_frame):
        try:
            tf = self.tf_buffer.lookup_transform('map', target_frame, Time())
            return (
                float(tf.transform.translation.x),
                float(tf.transform.translation.y),
            )
        except TransformException:
            return None

    def is_lifecycle_active(self, client):
        if not client.service_is_ready():
            return False
        future = client.call_async(GetState.Request())
        rclpy.spin_until_future_complete(self, future, timeout_sec=1.0)
        if not future.done() or future.result() is None:
            return False
        return future.result().current_state.id == State.PRIMARY_STATE_ACTIVE

    def wait_until_ready(self):
        self.get_logger().info('Waiting for /clock, TF (AMCL and GT), and Nav2 server...')
        while rclpy.ok():
            rclpy.spin_once(self, timeout_sec=0.1)
            if (
                self.sim_time is not None
                and self.get_pose_xy('base_link_gt') is not None
                and self.get_pose_xy('base_link') is not None
                and self.nav_client.wait_for_server(timeout_sec=0.1)
                and self.is_lifecycle_active(self.amcl_state_client)
                and self.is_lifecycle_active(self.bt_state_client)
            ):
                settle_until = self.sim_time + 1.5
                while rclpy.ok() and self.sim_time < settle_until:
                    rclpy.spin_once(self, timeout_sec=0.05)
                return
        raise RuntimeError('ROS stopped before navigation became ready')

    def build_goal(self):
        goal = NavigateThroughPoses.Goal()
        for wx, wy in WAYPOINTS:
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = float(wx)
            pose.pose.position.y = float(wy)
            pose.pose.orientation.w = 1.0
            goal.poses.append(pose)
        return goal

    def record_step(self):
        pose = self.get_pose_xy('base_link_gt')
        if pose is None:
            return
        x, y = pose
        elapsed = self.sim_time - self.start_time

        self.times.append(elapsed)
        self.gt_x.append(x)
        self.gt_y.append(y)

        while self.next_wp < len(WAYPOINTS):
            wx, wy = WAYPOINTS[self.next_wp]
            if math.hypot(x - wx, y - wy) <= REACH_RADIUS:
                self.reach_times[self.next_wp] = elapsed
                self.get_logger().info(
                    f'Reached waypoint {self.next_wp + 1}/{len(WAYPOINTS)} at t={elapsed:.2f}s'
                )
                self.next_wp += 1
            else:
                break

        if elapsed > self.time_limit and self.goal_handle is not None and not self.cancel_sent:
            self.get_logger().warn(f'Time limit {self.time_limit:.1f}s exceeded, canceling goal')
            self.goal_handle.cancel_goal_async()
            self.cancel_sent = True

    def check_success(self, status, total_time):
        all_reached = self.next_wp == len(WAYPOINTS)
        final_pose = self.get_pose_xy('base_link_gt')
        at_final = (
            final_pose is not None
            and math.hypot(
                final_pose[0] - WAYPOINTS[-1][0],
                final_pose[1] - WAYPOINTS[-1][1],
            )
            <= REACH_RADIUS
        )
        nav_ok = (status == GoalStatus.STATUS_SUCCEEDED) and at_final
        no_collision = not self.collision_detected
        in_time = total_time <= self.time_limit
        return all_reached and nav_ok and no_collision and in_time

    def save_results(self, success, status, total_time):
        os.makedirs(self.output_dir, exist_ok=True)
        out_path = os.path.join(self.output_dir, f'{self.run_name}.json')
        payload = {
            'run_name': self.run_name,
            'waypoints': WAYPOINTS,
            'reach_radius': REACH_RADIUS,
            'time_limit': self.time_limit,
            'reach_times': self.reach_times,
            'total_time': total_time,
            'status': int(status),
            'collision_detected': self.collision_detected,
            'collision_times': self.collision_times,
            'success': success,
            'times': self.times,
            'gt_x': self.gt_x,
            'gt_y': self.gt_y,
            'cmd_times': self.cmd_times,
        }
        with open(out_path, 'w', encoding='utf-8') as f:
            json.dump(payload, f, indent=2)
        self.get_logger().info(f'Saved results to {out_path}')

    def run(self):
        self.wait_until_ready()
        goal = self.build_goal()

        self.start_time = self.sim_time
        self.get_logger().info(f'Sending route with {len(WAYPOINTS)} waypoints...')

        send_future = self.nav_client.send_goal_async(goal)
        rclpy.spin_until_future_complete(self, send_future)
        self.goal_handle = send_future.result()

        if not self.goal_handle.accepted:
            raise RuntimeError('Nav2 rejected the goal!')

        result_future = self.goal_handle.get_result_async()
        while rclpy.ok() and not result_future.done():
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.sim_time is not None and (self.sim_time - self.start_time) > self.time_limit + 10.0:
                self.get_logger().error('Timed out waiting for Nav2 result after cancellation')
                break

        self.finished = True
        total_time = self.sim_time - self.start_time
        status = result_future.result().status if result_future.done() else GoalStatus.STATUS_ABORTED

        success = self.check_success(status, total_time)
        self.save_results(success, status, total_time)
        self.get_logger().info(
            f'Done: status={status}, time={total_time:.2f}s, '
            f'collision={self.collision_detected}, success={success}'
        )
        return success


def main():
    rclpy.init()
    node = RunExperiment()
    try:
        success = node.run()
        raise SystemExit(0 if success else 1)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
