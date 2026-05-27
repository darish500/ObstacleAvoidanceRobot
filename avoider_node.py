#!/usr/bin/env python3
"""
avoider_node.py — Reactive LiDAR obstacle avoidance
No AI, No SLAM — pure geometry.

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
  ✏️  EDIT ONLY THIS BLOCK
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━

  SAFE_DIST      — obstacle trigger distance in metres
                   0.6 = turns when something is 60 cm away

  LINEAR_SPEED   — forward speed m/s  (0.5 = fast)

  ANGULAR_SPEED  — turning speed rad/s

  FRONT_DEG      — half-width of front danger cone °

  TURN_DURATION  — seconds to keep turning before
                   re-checking. Key fix for oscillation:
                   robot commits to the turn fully before
                   deciding again. 1.0s at 0.8 rad/s
                   rotates the robot ~46°, enough to clear
                   the obstacle it just saw.

  MIN_RANGE      — filter out readings closer than this
                   (removes robot body self-detections)
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
"""

# ── ✏️  EDIT HERE ───────────────────────────────────
SAFE_DIST      = 0.7   # metres
LINEAR_SPEED   = 0.5   # m/s  — faster!
ANGULAR_SPEED  = 0.5   # rad/s
FRONT_DEG      = 30    # degrees half-width front cone
SIDE_DEG       = 75    # degrees side zone
MIN_RANGE      = 0.12  # metres — self-filter
TURN_DURATION  = 1.2   # seconds — commit to turn fully
# ───────────────────────────────────────────────────

import math
import time
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


def zone_min(ranges, angle_min, angle_inc, start_deg, end_deg):
    """Minimum valid range in an angular zone."""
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

        # State machine
        self._turning      = False   # True while committed to a turn
        self._turn_dir     = 1.0    # +1 left, -1 right
        self._turn_end     = 0.0    # wall-clock time when turn finishes
        self._last_dir     = 1.0    # remember last direction to avoid flip-flop

        self.get_logger().info(
            f'Ready — SAFE={SAFE_DIST}m  SPEED={LINEAR_SPEED}m/s  '
            f'TURN={ANGULAR_SPEED}rad/s for {TURN_DURATION}s'
        )

    def scan_cb(self, msg: LaserScan):
        now = time.monotonic()
        a_min = msg.angle_min
        a_inc = msg.angle_increment
        ranges = msg.ranges

        front = zone_min(ranges, a_min, a_inc, -FRONT_DEG,  FRONT_DEG)
        left  = zone_min(ranges, a_min, a_inc,  FRONT_DEG,  SIDE_DEG)
        right = zone_min(ranges, a_min, a_inc, -SIDE_DEG,  -FRONT_DEG)

        twist = Twist()

        # ── Still committed to a turn → keep turning, ignore scan ──────
        if self._turning:
            if now < self._turn_end:
                twist.linear.x  = 0.0
                twist.angular.z = ANGULAR_SPEED * self._turn_dir
                self.pub.publish(twist)
                self.get_logger().info(
                    f'TURNING {"LEFT " if self._turn_dir>0 else "RIGHT"}'
                    f'  {self._turn_end - now:.1f}s left'
                    f'  |  F={front:.2f} L={left:.2f} R={right:.2f}'
                )
                return
            else:
                # Turn complete — resume scanning
                self._turning = False
                self.get_logger().info('Turn complete — resuming')

        # ── Decision on fresh scan ──────────────────────────────────────
        if front > SAFE_DIST:
            # Clear — go straight
            twist.linear.x  = LINEAR_SPEED
            twist.angular.z = 0.0
            self.get_logger().info(
                f'CLEAR   F={front:.2f} L={left:.2f} R={right:.2f}'
            )
        else:
            # Obstacle — commit to a full turn
            # Pick direction toward most open space
            # If nearly equal, keep last direction (prevents flip-flop)
            if abs(left - right) < 0.15:
                self._turn_dir = self._last_dir
            elif left > right:
                self._turn_dir = 1.0    # left
            else:
                self._turn_dir = -1.0   # right

            self._last_dir  = self._turn_dir
            self._turning   = True
            self._turn_end  = now + TURN_DURATION

            twist.linear.x  = 0.0
            twist.angular.z = ANGULAR_SPEED * self._turn_dir

            self.get_logger().info(
                f'OBSTACLE F={front:.2f} L={left:.2f} R={right:.2f}'
                f'  → turning {"LEFT " if self._turn_dir>0 else "RIGHT"}'
                f' for {TURN_DURATION}s'
            )

        self.pub.publish(twist)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoider()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
