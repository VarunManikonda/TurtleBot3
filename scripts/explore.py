#!/usr/bin/env python3
"""Reactive wall-follower, so SLAM can map the arena without anyone driving.

Run it while the simulator and SLAM are both up (steps 1 and 2).  It hugs the
wall on the robot's right and keeps going for the requested number of seconds,
which covers the TurtleBot3 world well enough for a complete map.

    python3 explore.py          # 120 seconds (default)
    python3 explore.py 170      # longer, for a more complete map

Stop early with Ctrl+C.  Use 3_teleop.sh instead if you would rather drive.
"""
import math, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import TwistStamped

DURATION = float(sys.argv[1]) if len(sys.argv) > 1 else 120.0

class WallFollower(Node):
    def __init__(self):
        super().__init__('wall_follower')
        self.pub = self.create_publisher(TwistStamped, '/cmd_vel', 10)
        self.create_subscription(LaserScan, '/scan', self.cb, qos_profile_sensor_data)
        self.t0 = time.time()
        self.n = 0

    def sector(self, scan, centre_deg, half=15):
        """Minimum valid range over a sector centred on centre_deg."""
        n = len(scan.ranges)
        vals = []
        for off in range(-half, half + 1):
            idx = int(((centre_deg + off) % 360) / 360.0 * n)
            r = scan.ranges[idx % n]
            if math.isfinite(r) and scan.range_min < r < scan.range_max:
                vals.append(r)
        return min(vals) if vals else float('inf')

    def cb(self, scan):
        if time.time() - self.t0 > DURATION:
            self.publish(0.0, 0.0)
            rclpy.shutdown()
            return
        front = self.sector(scan, 0, 20)
        left  = self.sector(scan, 90, 25)
        right = self.sector(scan, 270, 25)

        TARGET = 0.55   # desired distance to the wall on the right
        if front < 0.45:
            v, w = 0.0, 0.9                      # wall ahead: turn left in place
        elif right < 0.30:
            v, w = 0.10, 0.7                     # too close on the right
        elif right > 1.6:
            v, w = 0.14, -0.6                    # lost the wall: curve right to find it
        else:
            err = TARGET - right
            v, w = 0.18, max(-0.8, min(0.8, -2.2 * err))
        self.publish(v, w)
        self.n += 1
        if self.n % 40 == 0:
            el = time.time() - self.t0
            print(f'  t={el:5.1f}s front={front:4.2f} right={right:4.2f} left={left:4.2f}', flush=True)

    def publish(self, v, w):
        m = TwistStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.header.frame_id = 'base_link'
        m.twist.linear.x = float(v)
        m.twist.angular.z = float(w)
        self.pub.publish(m)

rclpy.init()
node = WallFollower()
try:
    rclpy.spin(node)
except Exception:
    pass
try:
    node.publish(0.0, 0.0)
except Exception:
    pass
print('explore finished', flush=True)
