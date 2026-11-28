"""Patrol: drives a loop of waypoints with Nav2, like a delivery robot would.

Sends one NavigateToPose goal at a time through Nav2 (whose commands reach
the robot through the safety gate, see ``nav.launch.py``). When the alarm is
raised it cancels the goal, so Nav2 stops pushing commands at the blocked
gate. When the alarm is cleared it sends a stop command, which re-arms the
gate's restart interlock, and resumes the same goal.

Every goal outcome is published as JSON on ``/ids/nav_events`` so the
experiment runner can count failed goals.
"""

import json
import math
import time

from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist, TwistStamped
from nav2_msgs.action import NavigateToPose
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool, String

from robot_ids.compat import default_cmd_vel_stamped

# A loop through turtlebot3_world: between the pillars and round the outside.
# Checked against the Nav2 map; every point has at least 0.5 m of free space.
DEFAULT_WAYPOINTS = [0.55, -0.55, 1.9, -0.5, 0.5, 1.9, -0.55, 0.55, -0.5, -1.9, -2.0, -0.5]


class PatrolNode(Node):

    def __init__(self, **kwargs):
        super().__init__('patrol', **kwargs)
        self.declare_parameter('waypoints', DEFAULT_WAYPOINTS)  # x1, y1, x2, y2, ...
        self.declare_parameter('cmd_vel_stamped', default_cmd_vel_stamped())
        self.declare_parameter('rearm_hold_s', 1.0)
        self.declare_parameter('goal_timeout_s', 120.0)
        p = lambda name: self.get_parameter(name).value  # noqa: E731
        flat = list(p('waypoints'))
        self.waypoints = list(zip(flat[0::2], flat[1::2]))
        self.index = 0

        self.client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.stamped = p('cmd_vel_stamped')
        self.stop_pub = self.create_publisher(TwistStamped if self.stamped else Twist,
                                              'cmd_vel_in', 10)
        self.event_pub = self.create_publisher(String, '/ids/nav_events', 10)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.create_subscription(Bool, '/ids/attack_detected', self.on_alarm, latched)
        self.create_timer(0.2, self.on_timer, clock=Clock(clock_type=ClockType.STEADY_TIME))

        self.alarm = False
        self.goal_handle = None
        self.pending = False     # a goal request is on its way
        self.resume_at = None    # wall time to resume after an alarm
        self.sent_at = None
        self.get_logger().info(f'Patrolling {len(self.waypoints)} waypoints')

    # --- alarm handling --------------------------------------------------

    def on_alarm(self, msg):
        if msg.data and not self.alarm:
            self.get_logger().info('Alarm: cancelling the goal')
            self.cancel()
        if not msg.data and self.alarm:
            self.get_logger().info('Alarm cleared: re-arming the gate, then resuming')
            self.resume_at = time.monotonic() + self.get_parameter('rearm_hold_s').value
        self.alarm = msg.data

    def cancel(self):
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    def send_stop(self):
        msg = TwistStamped() if self.stamped else Twist()
        if self.stamped:
            msg.header.stamp = self.get_clock().now().to_msg()
        self.stop_pub.publish(msg)

    # --- goals -----------------------------------------------------------

    def on_timer(self):
        if self.alarm:
            return
        if self.resume_at is not None:
            self.send_stop()  # re-arms the safety gate
            if time.monotonic() < self.resume_at:
                return
            self.resume_at = None
        if self.goal_handle is None and not self.pending:
            if self.client.server_is_ready():
                self.send_goal()
        elif self.sent_at is not None and (
                time.monotonic() - self.sent_at > self.get_parameter('goal_timeout_s').value):
            self.get_logger().warn('Goal timed out, moving on')
            self.publish_event('timeout')
            self.cancel()
            self.index = (self.index + 1) % len(self.waypoints)

    def send_goal(self):
        x, y = self.waypoints[self.index]
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        # Face the next waypoint when we get there.
        nx, ny = self.waypoints[(self.index + 1) % len(self.waypoints)]
        yaw = math.atan2(ny - y, nx - x)
        goal.pose.pose.orientation.z = math.sin(yaw / 2.0)
        goal.pose.pose.orientation.w = math.cos(yaw / 2.0)
        self.pending = True
        self.sent_at = time.monotonic()
        self.get_logger().info(f'Goal {self.index}: ({x:.2f}, {y:.2f})')
        self.client.send_goal_async(goal).add_done_callback(self.on_goal_response)

    def on_goal_response(self, future):
        self.pending = False
        handle = future.result()
        if not handle.accepted:
            self.get_logger().warn('Goal rejected; retrying')
            return
        if self.alarm:  # the alarm went off while the goal was on its way
            handle.cancel_goal_async()
            return
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(
            lambda f, h=handle: self.on_result(h, f))

    def on_result(self, handle, future):
        if handle is not self.goal_handle:
            return  # a goal we already cancelled
        status = future.result().status
        self.goal_handle = None
        if status == GoalStatus.STATUS_SUCCEEDED:
            self.publish_event('reached')
            self.index = (self.index + 1) % len(self.waypoints)
        elif status != GoalStatus.STATUS_CANCELED:
            # Aborted: Nav2 gave up (no path, or stuck). Try the next one.
            self.get_logger().warn(f'Goal {self.index} failed (status {status})')
            self.publish_event('failed')
            self.index = (self.index + 1) % len(self.waypoints)

    def publish_event(self, outcome):
        t = self.get_clock().now().nanoseconds * 1e-9
        self.event_pub.publish(String(data=json.dumps(
            {'t': round(t, 3), 'goal': self.index, 'outcome': outcome,
             'duration_s': round(time.monotonic() - (self.sent_at or time.monotonic()), 2)})))


def main(args=None):
    rclpy.init(args=args)
    node = PatrolNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
