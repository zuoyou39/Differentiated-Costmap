#!/usr/bin/env python3
"""Relay RViz '2D Goal Pose' (/goal_pose) to Nav2 NavigateToPose action.

Also listens to /initialpose so users who only click '2D Pose Estimate'
get a clear log that navigation still needs '2D Goal Pose'.
"""

import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped
from visualization_msgs.msg import Marker
from action_msgs.msg import GoalStatus
from nav2_msgs.action import NavigateToPose


class GoalPoseBridge(Node):
    def __init__(self):
        super().__init__('goal_pose_bridge')
        self._client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self._goal_handle = None
        self._have_initial_pose = False

        # RViz '2D Goal Pose' typically uses RELIABLE + VOLATILE
        qos_reliable = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
        )
        # Some tools use BEST_EFFORT
        qos_be = QoSProfile(
            depth=10,
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
        )

        self.create_subscription(PoseStamped, '/goal_pose', self._on_goal, qos_reliable)
        self.create_subscription(PoseStamped, '/goal_pose', self._on_goal, qos_be)
        # Common alternate topic names
        self.create_subscription(PoseStamped, '/goal_pose_nav2', self._on_goal, qos_reliable)
        self.create_subscription(
            PoseWithCovarianceStamped, '/initialpose', self._on_initial, qos_reliable)

        self._marker_pub = self.create_publisher(Marker, '/goal_pose_marker', 10)

        self.get_logger().info(
            "goal_pose_bridge ready: /goal_pose -> /navigate_to_pose (+ /goal_pose_marker). "
            "NOTE: RViz '2D Pose Estimate' only localizes; use '2D Goal Pose' to navigate.")

    def _on_initial(self, msg: PoseWithCovarianceStamped):
        self._have_initial_pose = True
        self.get_logger().info(
            f"received /initialpose (2D Pose Estimate) at "
            f"({msg.pose.pose.position.x:.2f}, {msg.pose.pose.position.y:.2f}). "
            f"Localization only — now click **2D Goal Pose** to start navigation.")

    def _publish_marker(self, pose: PoseStamped, accepted: bool):
        m = Marker()
        m.header = pose.header
        if not m.header.frame_id:
            m.header.frame_id = 'map'
        m.ns = 'nav_goal'
        m.id = 0
        m.type = Marker.ARROW
        m.action = Marker.ADD
        m.pose = pose.pose
        m.scale.x = 0.6
        m.scale.y = 0.08
        m.scale.z = 0.08
        if accepted:
            m.color.r, m.color.g, m.color.b, m.color.a = 0.1, 1.0, 0.2, 1.0
        else:
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.8, 0.0, 1.0
        m.lifetime.sec = 0
        self._marker_pub.publish(m)

    def _on_goal(self, msg: PoseStamped):
        self.get_logger().info(
            f"received /goal_pose ({msg.pose.position.x:.2f}, {msg.pose.position.y:.2f}) "
            f"frame={msg.header.frame_id or 'map'}")

        self._publish_marker(msg, accepted=False)

        if not self._have_initial_pose:
            self.get_logger().warn(
                "No /initialpose seen yet. If map->odom TF is missing, "
                "set 2D Pose Estimate first, then 2D Goal Pose again.")

        if not self._client.server_is_ready():
            if not self._client.wait_for_server(timeout_sec=2.0):
                self.get_logger().error(
                    'navigate_to_pose action server not available '
                    '(is bt_navigator active / lifecycle up?)')
                return

        if self._goal_handle is not None:
            try:
                self._goal_handle.cancel_goal_async()
            except Exception:
                pass

        goal = NavigateToPose.Goal()
        goal.pose = msg
        if not goal.pose.header.frame_id:
            goal.pose.header.frame_id = 'map'
        if goal.pose.header.stamp.sec == 0 and goal.pose.header.stamp.nanosec == 0:
            goal.pose.header.stamp = self.get_clock().now().to_msg()

        send_future = self._client.send_goal_async(goal)
        send_future.add_done_callback(
            lambda f, p=msg: self._goal_response_cb(f, p))

    def _goal_response_cb(self, future, pose_msg: PoseStamped):
        try:
            goal_handle = future.result()
        except Exception as e:
            self.get_logger().error(f'send_goal failed: {e}')
            return

        if not goal_handle.accepted:
            self.get_logger().warn(
                'goal REJECTED by bt_navigator '
                '(often: robot in lethal cost / no valid path / TF missing). '
                'Drive to free space with teleop, re-set 2D Pose Estimate, retry Goal.')
            return

        self._goal_handle = goal_handle
        self._publish_marker(pose_msg, accepted=True)
        self.get_logger().info('goal ACCEPTED by bt_navigator')
        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_cb)

    def _result_cb(self, future):
        try:
            result = future.result()
            status = result.status
        except Exception as e:
            self.get_logger().error(f'result failed: {e}')
            return
        names = {
            GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
            GoalStatus.STATUS_ABORTED: 'ABORTED',
            GoalStatus.STATUS_CANCELED: 'CANCELED',
        }
        self.get_logger().info(
            f'navigate_to_pose finished: {names.get(status, status)}')


def main():
    rclpy.init()
    node = GoalPoseBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
