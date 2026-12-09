#!/usr/bin/env python3
"""Localise the robot, send one Nav2 goal, and report whether it arrived.

    python3 nav_goal_test.py 0.5 1.2        # x y in the map frame

Exit status: 0 succeeded, 1 setup problem, 2 timed out, 3 Nav2 aborted.
Used by test_pipeline.sh, but it works on its own while Nav2 is running.

Two failure modes this script is deliberate about:

  * The goal must lie inside the saved map, or the planner refuses it with
    "Goal Coordinates of(x, y) was outside bounds".  The map frame's origin is
    wherever the robot stood when SLAM started, not the Gazebo world origin,
    so sensible-looking world coordinates can easily fall outside it.
  * bt_navigator may still be inactive just after launch, so the first goal
    can be rejected.  Retrying a few times is normal, not a failure.
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

LATCHING = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)
STATUS = {2: 'EXECUTING', 4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}


class NavTest(Node):
    def __init__(self):
        super().__init__('nav_goal_test')
        self.odom = None
        self.amcl = None
        self.create_subscription(Odometry, '/odom', self._odom, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._amcl, LATCHING)
        self.initial = self.create_publisher(
            PoseWithCovarianceStamped, '/initialpose', 10)
        self.client = ActionClient(self, NavigateToPose, '/navigate_to_pose')

    def _odom(self, m):
        self.odom = m

    def _amcl(self, m):
        self.amcl = m

    def spin(self, seconds):
        end = time.time() + seconds
        while time.time() < end:
            rclpy.spin_once(self, timeout_sec=0.2)


def main():
    if len(sys.argv) < 3:
        print(__doc__)
        return 1
    goal_x, goal_y = float(sys.argv[1]), float(sys.argv[2])

    rclpy.init()
    node = NavTest()

    print('1. waiting for /odom...', flush=True)
    t0 = time.time()
    while node.odom is None and time.time() - t0 < 30:
        rclpy.spin_once(node, timeout_sec=0.2)
    if node.odom is None:
        print('   ERROR: no /odom -- is the simulator running?')
        return 1
    p = node.odom.pose.pose
    print(f'   robot at x={p.position.x:.2f} y={p.position.y:.2f}', flush=True)

    print('2. publishing /initialpose until AMCL localises...', flush=True)
    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'
    msg.pose.pose = p
    msg.pose.covariance[0] = 0.25
    msg.pose.covariance[7] = 0.25
    msg.pose.covariance[35] = 0.068
    t0 = time.time()
    while node.amcl is None and time.time() - t0 < 120:
        msg.header.stamp = node.get_clock().now().to_msg()
        node.initial.publish(msg)
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.amcl is not None:
                break
    if node.amcl is None:
        print('   ERROR: AMCL never localised -- is Nav2 running?')
        return 1
    a = node.amcl.pose.pose.position
    print(f'   AMCL localised at x={a.x:.2f} y={a.y:.2f}', flush=True)

    print('3. waiting for /navigate_to_pose action server...', flush=True)
    if not node.client.wait_for_server(timeout_sec=90):
        print('   ERROR: action server never appeared')
        return 1
    print('   action server up', flush=True)

    goal = NavigateToPose.Goal()
    goal.pose.header.frame_id = 'map'
    goal.pose.pose.position.x = goal_x
    goal.pose.pose.position.y = goal_y
    goal.pose.pose.orientation.w = 1.0
    print(f'4. sending goal x={goal_x} y={goal_y}', flush=True)

    handle = None
    for attempt in range(1, 7):
        goal.pose.header.stamp = node.get_clock().now().to_msg()
        future = node.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, future, timeout_sec=20)
        handle = future.result()
        if handle is not None and handle.accepted:
            break
        print(f'   attempt {attempt}: bt_navigator not ready yet, retrying...',
              flush=True)
        node.spin(5)
    if handle is None or not handle.accepted:
        print('   ERROR: goal never accepted. bt_navigator probably stayed '
              'inactive because the initial pose arrived too late; restart Nav2.')
        return 1
    print('   goal ACCEPTED', flush=True)

    result_future = handle.get_result_async()
    t0 = time.time()
    while not result_future.done() and time.time() - t0 < 300:
        rclpy.spin_once(node, timeout_sec=0.5)
    if not result_future.done():
        print('5. TIMEOUT waiting for the result')
        return 2

    status = result_future.result().status
    end = node.odom.pose.pose.position
    dist = math.hypot(end.x - goal_x, end.y - goal_y)
    print(f'5. result = {STATUS.get(status, status)}')
    print(f'   ended at x={end.x:.2f} y={end.y:.2f} ({dist:.2f} m from goal)')
    return 0 if status == 4 else 3


if __name__ == '__main__':
    sys.exit(main())
