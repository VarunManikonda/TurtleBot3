#!/usr/bin/env python3
"""Publish Nav2's initial pose (the scripted equivalent of RViz's "2D Pose Estimate").

Nav2's global_costmap refuses to activate until the map->base_link transform
exists, and that transform only appears once AMCL has an initial pose.  If no
pose arrives within the costmap's timeout, lifecycle_manager_navigation aborts
bringup and bt_navigator stays inactive forever -- goals are then rejected with
"Action server is inactive", even if you set the pose later.  So set it early.

    python3 set_initial_pose.py              # use the robot's current odometry
    python3 set_initial_pose.py 0.5 1.2      # explicit x y (map frame)
    python3 set_initial_pose.py 0.5 1.2 1.57 # explicit x y yaw(rad)
"""
import math
import sys
import time

import rclpy
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

TIMEOUT = 120.0

LATCHING = QoSProfile(
    depth=1,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    reliability=ReliabilityPolicy.RELIABLE,
)


class PoseSetter(Node):
    def __init__(self):
        super().__init__('set_initial_pose')
        self.odom = None
        self.amcl = None
        self.create_subscription(Odometry, '/odom', self._odom, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, '/amcl_pose', self._amcl, LATCHING)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)

    def _odom(self, m):
        self.odom = m

    def _amcl(self, m):
        self.amcl = m


def main():
    args = sys.argv[1:]
    rclpy.init()
    node = PoseSetter()

    msg = PoseWithCovarianceStamped()
    msg.header.frame_id = 'map'

    if len(args) >= 2:
        yaw = float(args[2]) if len(args) >= 3 else 0.0
        msg.pose.pose.position.x = float(args[0])
        msg.pose.pose.position.y = float(args[1])
        msg.pose.pose.orientation.z = math.sin(yaw / 2)
        msg.pose.pose.orientation.w = math.cos(yaw / 2)
        print(f'using supplied pose x={args[0]} y={args[1]} yaw={yaw}')
    else:
        print('waiting for /odom to read the robot\'s current pose...')
        t0 = time.time()
        while node.odom is None and time.time() - t0 < 30:
            rclpy.spin_once(node, timeout_sec=0.2)
        if node.odom is None:
            print('ERROR: no /odom. Is the simulator running?')
            return 1
        msg.pose.pose = node.odom.pose.pose
        p = msg.pose.pose.position
        print(f'using odometry pose x={p.x:.2f} y={p.y:.2f}')

    # A little uncertainty helps AMCL's particle filter settle.
    msg.pose.covariance[0] = 0.25
    msg.pose.covariance[7] = 0.25
    msg.pose.covariance[35] = 0.068

    print('publishing /initialpose until AMCL confirms...')
    t0 = time.time()
    while node.amcl is None and time.time() - t0 < TIMEOUT:
        msg.header.stamp = node.get_clock().now().to_msg()
        node.pub.publish(msg)
        for _ in range(10):
            rclpy.spin_once(node, timeout_sec=0.2)
            if node.amcl is not None:
                break

    if node.amcl is None:
        print(f'ERROR: AMCL did not localise within {TIMEOUT:.0f}s. Is Nav2 running?')
        return 1

    a = node.amcl.pose.pose.position
    print(f'AMCL localised at x={a.x:.2f} y={a.y:.2f} -- robot is ready for goals')
    return 0


if __name__ == '__main__':
    sys.exit(main())
