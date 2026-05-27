#!/usr/bin/env python3
"""
avoider_node.py — Reactive LiDAR obstacle avoidance
No AI, No SLAM — pure geometry.

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
  ✏️  EDIT ONLY THIS BLOCK

  SAFE_DIST     — trigger distance in metres
  LINEAR_SPEED  — forward speed m/s
  BACKUP_SPEED  — reverse speed m/s
  ANGULAR_SPEED — turning speed rad/s

  BACKUP_SCANS  — how many LiDAR scans to reverse
                  LiDAR runs at 10Hz, so 10 = 1 second
                  8 scans = 0.8s of backing up

  TURN_SCANS    — how many scans to rotate
                  90° at 0.8 rad/s needs ~2s = 20 scans
                  Increase if robot doesn't turn enough
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
"""

# ── ✏️  EDIT HERE ───────────────────────────────────
SAFE_DIST      = 0.7    # metres
LINEAR_SPEED   = 0.5    # m/s forward
BACKUP_SPEED   = 0.3    # m/s reverse
ANGULAR_SPEED  = 0.8    # rad/s turning
FRONT_DEG      = 30     # degrees half-width
SIDE_DEG       = 90     # degrees
MIN_RANGE      = 0.12   # metres self-filter

BACKUP_SCANS   = 8      # scans to reverse  (10Hz → 8 = 0.8s)
TURN_SCANS     = 20     # scans to turn 90° (10Hz → 20 = 2.0s)
# ───────────────────────────────────────────────────

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist

FORWARD = 0
BACKUP  = 1
TURNING = 2


def zone_min(ranges, angle_min, angle_inc, start_deg, end_deg):
    n = len(ranges)
    i0 = max(0, min(n-1, int(round((math.radians(start_deg) - angle_min) / angle_inc))))
    i1 = max(0, min(n-1, int(round((math.radians(end_deg)   - angle_min) / angle_inc))))
    if i0 > i1:
        i0, i1 = i1, i0
    valid = [r for r in ranges[i0:i1+1] if math.isfinite(r) and MIN_RANGE < r < 15.0]
    return min(valid) if valid else SAFE_DIST * 3.0


class ObstacleAvoider(Node):

    def __init__(self):
        super().__init__('obstacle_avoider')
        self.sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, 10)
        self.pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self._state      = FORWARD
        self._count      = 0      # scan counter for current phase
        self._turn_dir   = 1.0    # +1 left, -1 right
        self._last_dir   = 1.0

        self.get_logger().info(
            f'Ready | safe={SAFE_DIST}m  fwd={LINEAR_SPEED}m/s  '
            f'back={BACKUP_SCANS}scans  turn={TURN_SCANS}scans'
        )

    def _pub(self, lin, ang):
        t = Twist()
        t.linear.x  = float(lin)
        t.angular.z = float(ang)
        self.pub.publish(t)

    def scan_cb(self, msg: LaserScan):
        ranges = msg.ranges
        a_min  = msg.angle_min
        a_inc  = msg.angle_increment

        front = zone_min(ranges, a_min, a_inc, -FRONT_DEG,  FRONT_DEG)
        left  = zone_min(ranges, a_min, a_inc,  FRONT_DEG,  SIDE_DEG)
        right = zone_min(ranges, a_min, a_inc, -SIDE_DEG,  -FRONT_DEG)

        # ── BACKUP phase ─────────────────────────────────────────────────
        if self._state == BACKUP:
            self._count += 1
            self._pub(-BACKUP_SPEED, 0.0)
            self.get_logger().info(
                f'BACKUP {self._count}/{BACKUP_SCANS}'
                f'  F={front:.2f} L={left:.2f} R={right:.2f}'
            )
            if self._count >= BACKUP_SCANS:
                # Backup done — decide turn direction NOW with fresh scan
                if abs(left - right) < 0.15:
                    self._turn_dir = self._last_dir
                elif left > right:
                    self._turn_dir =  1.0   # left more open
                else:
                    self._turn_dir = -1.0   # right more open
                self._last_dir = self._turn_dir
                self._state = TURNING
                self._count = 0
                self.get_logger().info(
                    f'Backup done → turning {"LEFT" if self._turn_dir>0 else "RIGHT"}'
                    f' for {TURN_SCANS} scans'
                )
            return

        # ── TURNING phase ─────────────────────────────────────────────────
        if self._state == TURNING:
            self._count += 1
            self._pub(0.0, ANGULAR_SPEED * self._turn_dir)
            self.get_logger().info(
                f'TURN {"LEFT " if self._turn_dir>0 else "RIGHT"}'
                f' {self._count}/{TURN_SCANS}'
                f'  F={front:.2f} L={left:.2f} R={right:.2f}'
            )
            if self._count >= TURN_SCANS:
                self._state = FORWARD
                self._count = 0
                self.get_logger().info('Turn done → FORWARD')
            return

        # ── FORWARD phase ─────────────────────────────────────────────────
        if front > SAFE_DIST:
            self._pub(LINEAR_SPEED, 0.0)
            self.get_logger().info(
                f'CLEAR   F={front:.2f} L={left:.2f} R={right:.2f}'
            )
        else:
            self.get_logger().info(
                f'OBSTACLE F={front:.2f} L={left:.2f} R={right:.2f}'
                f' → BACKUP {BACKUP_SCANS} scans'
            )
            self._state = BACKUP
            self._count = 0
            self._pub(-BACKUP_SPEED, 0.0)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node._pub(0.0, 0.0)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
