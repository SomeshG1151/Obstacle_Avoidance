#!/usr/bin/env python3
"""
Obstacle & Wall Avoidance Bot
==============================
Uses a 360-degree LIDAR scan divided into angular sectors for reactive navigation.

Sectors (robot faces +X / forward):
  FRONT       : -30° to +30°
  FRONT_LEFT  : +30° to +75°
  FRONT_RIGHT : -75° to -30°
  LEFT        : +75° to +120°
  RIGHT       : -120° to -75°
  BACK        : ±120° to ±180°

State Machine:
  forward      → Drive straight when all clear
  turn_left    → Obstacle ahead, more space on the left
  turn_right   → Obstacle ahead, more space on the right
  wall_follow  → Very close to a side wall, gently steer away
  recovery     → Stuck / surrounded, rotate in place
"""

import math
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from geometry_msgs.msg import Twist


# ─────────────────────────── tuneable constants ──────────────────────────────
FRONT_SAFE_DIST   = 0.55   # m — clear path ahead threshold
FRONT_STOP_DIST   = 0.30   # m — must stop / turn threshold
SIDE_SAFE_DIST    = 0.35   # m — comfortable side clearance
LINEAR_SPEED      = 0.30   # m/s — nominal forward speed
ANGULAR_SPEED     = 0.80   # rad/s — nominal turn speed
RECOVERY_ANGULAR  = 1.20   # rad/s — recovery spin speed
CONTROL_RATE      = 10.0   # Hz

# Sector angular bounds in DEGREES (robot +X = 0°, CCW positive)
SECTORS = {
    "front":       (-30,   30),
    "front_left":  ( 30,   75),
    "front_right": (-75,  -30),
    "left":        ( 75,  120),
    "right":       (-120, -75),
    "back_left":   (120,  180),
    "back_right":  (-180,-120),
}
# ─────────────────────────────────────────────────────────────────────────────


class ObstacleAvoidanceBot(Node):

    def __init__(self):
        super().__init__("obstacle_avoidance_bot")

        # Publishers / Subscribers
        self.cmd_pub = self.create_publisher(
            Twist, "/wheel_controller/cmd_vel_unstamped", 10
        )
        self.create_subscription(LaserScan, "/scan", self._lidar_cb, 10)
        self.create_timer(1.0 / CONTROL_RATE, self._control_loop)

        # Latest computed sector distances
        self.regions: dict[str, float] = {k: float("inf") for k in SECTORS}
        self.state = "forward"
        self.get_logger().info("ObstacleAvoidanceBot started ✅")

    # ─────────────────────────── LIDAR callback ──────────────────────────────

    def _sector_min(
        self,
        ranges: list,
        angle_min: float,
        angle_inc: float,
        deg_start: float,
        deg_end: float,
    ) -> float:
        """Return the minimum valid range within [deg_start, deg_end]."""
        rad_s = math.radians(deg_start)
        rad_e = math.radians(deg_end)

        # Convert angles to indices
        idx_s = int((rad_s - angle_min) / angle_inc)
        idx_e = int((rad_e - angle_min) / angle_inc)

        # Clamp to valid range
        n = len(ranges)
        idx_s = max(0, min(idx_s, n - 1))
        idx_e = max(0, min(idx_e, n - 1))

        if idx_s > idx_e:
            idx_s, idx_e = idx_e, idx_s

        sector = ranges[idx_s : idx_e + 1]
        valid = [
            r
            for r in sector
            if r > 0.05 and not math.isinf(r) and not math.isnan(r)
        ]
        return min(valid) if valid else float("inf")

    def _lidar_cb(self, msg: LaserScan):
        ai  = msg.angle_min
        inc = msg.angle_increment
        r   = list(msg.ranges)

        for name, (deg_s, deg_e) in SECTORS.items():
            self.regions[name] = self._sector_min(r, ai, inc, deg_s, deg_e)

        self.get_logger().debug(
            f"F:{self.regions['front']:.2f}  "
            f"FL:{self.regions['front_left']:.2f}  "
            f"FR:{self.regions['front_right']:.2f}  "
            f"L:{self.regions['left']:.2f}  "
            f"R:{self.regions['right']:.2f}"
        )

    # ─────────────────────────── control loop ────────────────────────────────

    def _control_loop(self):
        f   = self.regions["front"]
        fl  = self.regions["front_left"]
        fr  = self.regions["front_right"]
        l   = self.regions["left"]
        r   = self.regions["right"]
        bl  = self.regions["back_left"]
        br  = self.regions["back_right"]

        twist = Twist()
        prev_state = self.state

        # ── Priority decision tree ────────────────────────────────────────────

        if f > FRONT_SAFE_DIST and fl > SIDE_SAFE_DIST and fr > SIDE_SAFE_DIST:
            # ✅ Path clear — go straight
            self.state = "forward"
            twist.linear.x  =  LINEAR_SPEED
            twist.angular.z =  0.0

        elif f > FRONT_SAFE_DIST and fl < SIDE_SAFE_DIST and fr > SIDE_SAFE_DIST:
            # ⬅ Too close to left wall — nudge right
            self.state = "wall_follow_right"
            twist.linear.x  =  LINEAR_SPEED * 0.6
            twist.angular.z = -ANGULAR_SPEED * 0.45

        elif f > FRONT_SAFE_DIST and fr < SIDE_SAFE_DIST and fl > SIDE_SAFE_DIST:
            # ➡ Too close to right wall — nudge left
            self.state = "wall_follow_left"
            twist.linear.x  =  LINEAR_SPEED * 0.6
            twist.angular.z =  ANGULAR_SPEED * 0.45

        elif f > FRONT_SAFE_DIST and fl < SIDE_SAFE_DIST and fr < SIDE_SAFE_DIST:
            # 😬 Corridor — drive forward carefully
            self.state = "forward_corridor"
            twist.linear.x  =  LINEAR_SPEED * 0.5
            # Steer toward the side with more room
            twist.angular.z = (fr - fl) * 0.6

        elif f <= FRONT_STOP_DIST and l < SIDE_SAFE_DIST and r < SIDE_SAFE_DIST:
            # 🔴 Fully boxed in — spin to find exit
            self.state = "recovery"
            twist.linear.x  =  0.0
            twist.angular.z =  RECOVERY_ANGULAR

        elif f <= FRONT_SAFE_DIST and fl >= fr:
            # 🔄 Obstacle ahead, more clear space on left — turn left
            self.state = "turn_left"
            slow_fwd = max(0.0, (f - FRONT_STOP_DIST) / (FRONT_SAFE_DIST - FRONT_STOP_DIST))
            twist.linear.x  =  LINEAR_SPEED * slow_fwd * 0.3
            twist.angular.z =  ANGULAR_SPEED

        elif f <= FRONT_SAFE_DIST and fr > fl:
            # 🔄 Obstacle ahead, more clear space on right — turn right
            self.state = "turn_right"
            slow_fwd = max(0.0, (f - FRONT_STOP_DIST) / (FRONT_SAFE_DIST - FRONT_STOP_DIST))
            twist.linear.x  =  LINEAR_SPEED * slow_fwd * 0.3
            twist.angular.z = -ANGULAR_SPEED

        else:
            # Fallback — slow reverse + turn
            self.state = "recovery"
            twist.linear.x  = -LINEAR_SPEED * 0.3
            twist.angular.z =  RECOVERY_ANGULAR

        if self.state != prev_state:
            self.get_logger().info(f"State: {prev_state} → {self.state}")

        self.cmd_pub.publish(twist)


# ─────────────────────────── entry point ─────────────────────────────────────

def main(args=None):
    rclpy.init(args=args)
    node = ObstacleAvoidanceBot()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
