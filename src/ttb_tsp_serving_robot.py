#!/usr/bin/env python3
"""
ROS2 TurtleBot serving robot.

Accepts a set of table numbers, computes the shortest visit order via brute-force TSP,
navigates to each table using a Go-to-Goal controller, avoids obstacles with a LiDAR-based
BYPASS state machine, advances to the next table on IMU tap detection, and returns to origin
when all deliveries are complete.

Tested on TurtleBot3 Burger (ROS2 Humble) and The Construct simulation platform.

Usage:
    python3 ttb_tsp_serving_robot.py
"""

import math
import time
import itertools
import threading

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, QoSReliabilityPolicy, QoSHistoryPolicy, QoSDurabilityPolicy

from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan, Imu
from geometry_msgs.msg import Twist

# Predefined table positions in the local coordinate frame (meters).
# Origin (0, 0) is the kitchen / service station.
TABLE_LOCATIONS = {
    1: ( 1.0,  1.0),
    2: ( 0.5,  2.0),
    3: ( 2.0,  3.0),
    4: ( 0.0,  3.0),
    5: (-1.0,  2.0),
    6: (-3.0,  3.0),
}


# ---------------------------------------------------------------------------
# Math helpers
# ---------------------------------------------------------------------------

def ang_wrap(a: float) -> float:
    """Wrap angle to (-pi, pi]."""
    while a <= -math.pi:
        a += 2.0 * math.pi
    while a > math.pi:
        a -= 2.0 * math.pi
    return a


def ang_diff(a: float, b: float) -> float:
    return ang_wrap(a - b)


# ---------------------------------------------------------------------------
# ROS2 Node
# ---------------------------------------------------------------------------

class TspServingRobot(Node):
    def __init__(self):
        super().__init__("tsp_serving_robot")

        # --- Control rate ---
        self.cmd_rate_hz = 20.0
        self.dt = 1.0 / self.cmd_rate_hz

        # --- Go-to-Goal gains ---
        self.v_max = 0.18           # m/s
        self.w_max = 0.8            # rad/s
        self.Kv    = 0.25           # linear proportional gain
        self.Kg    = 0.90           # angular proportional gain
        self.dist_tol = 0.20        # arrival tolerance (m)

        # --- IMU tap / bump detection ---
        self.bump_threshold = 1.0   # m/s^2 lateral jerk to register a tap
        self.bump_cooldown  = 1.5   # seconds to ignore bumps after arrival

        # --- LiDAR obstacle avoidance ---
        self.rotate_only_thresh = 0.95      # rad: rotate in place if heading error exceeds this
        self.front_narrow  = (180, 360)     # scan indices for the narrow front window
        self.range_cap     = 3.5            # cap raw ranges at this value (m)
        self.range_min_valid = 0.03         # discard ranges below this (m)

        # Diagonal windows used to decide which side to bypass toward
        self.diag_window = 45
        self.fr_center   = 200              # front-right window center index
        self.fl_center   = 340              # front-left window center index

        # BYPASS thresholds
        self.block_dist         = 0.60      # enter bypass when front < this (m)
        self.clear_dist         = 0.70      # exit bypass when front > this (m)
        self.clear_count_needed = 6         # consecutive clear cycles before resuming
        self.clear_count        = 0
        self.docking_ignore_dist = 0.60     # suppress obstacle check when nearly arrived

        # BYPASS state machine
        self.bypass_state          = "NONE"
        self.bypass_dir            = 0              # +1 = left, -1 = right
        self.bypass_yaw_start      = 0.0
        self.bypass_turn_angle     = math.radians(70.0)
        self.bypass_turn_w         = 0.75
        self.bypass_forward_v      = 0.12
        self.bypass_forward_w      = 0.35
        self.bypass_forward_time   = 1.3
        self.bypass_forward_start_t = 0.0
        self.turn_hysteresis_ratio = 1.10   # prevents flip-flopping between bypass sides

        # --- Pose state ---
        self.x = self.y = self.th = 0.0
        self.initial_x  = None
        self.initial_y  = None
        self.initial_th = None
        self.initialized = False

        self.last_scan = None
        self.have_scan = False

        # --- Navigation state ---
        self.current_goal     = None
        self.current_table_id = None
        self.path_queue       = []
        self.state            = "IDLE"
        self.serve_start_time = 0.0

        # --- ROS2 setup ---
        sensor_qos = QoSProfile(
            reliability=QoSReliabilityPolicy.BEST_EFFORT,
            history=QoSHistoryPolicy.KEEP_LAST,
            depth=5,
            durability=QoSDurabilityPolicy.VOLATILE
        )

        self.sub_odom = self.create_subscription(Odometry,  "/TTB04/odom",    self.odom_cb,  sensor_qos)
        self.sub_scan = self.create_subscription(LaserScan, "/TTB04/scan",    self.scan_cb,  sensor_qos)
        self.sub_imu  = self.create_subscription(Imu,       "/TTB04/imu",     self.imu_cb,   sensor_qos)
        self.pub_cmd  = self.create_publisher(  Twist,      "/TTB04/cmd_vel", 10)

        self.timer = self.create_timer(self.dt, self.control_loop)
        self.get_logger().info("Serving robot started. Waiting for odometry...")

    # -----------------------------------------------------------------------
    # Sensor callbacks
    # -----------------------------------------------------------------------

    def scan_cb(self, msg: LaserScan):
        ranges = list(msg.ranges)
        if not ranges:
            return
        for i, r in enumerate(ranges):
            if math.isnan(r) or math.isinf(r) or r < self.range_min_valid:
                ranges[i] = self.range_cap
            else:
                ranges[i] = min(r, self.range_cap)
        self.last_scan = ranges
        self.have_scan = True

    def odom_cb(self, msg: Odometry):
        px = msg.pose.pose.position.x
        py = msg.pose.pose.position.y
        q  = msg.pose.pose.orientation
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        raw_th = math.atan2(siny_cosp, cosy_cosp)

        # Lock origin on first message; all subsequent poses are relative to it.
        if self.initial_x is None:
            self.initial_x  = px
            self.initial_y  = py
            self.initial_th = raw_th
            self.initialized = True
            self.get_logger().info(f"Origin locked at raw ({px:.2f}, {py:.2f})")
            return

        dx = px - self.initial_x
        dy = py - self.initial_y
        c0 = math.cos(self.initial_th)
        s0 = math.sin(self.initial_th)
        self.x  =  dx * c0 + dy * s0
        self.y  = -dx * s0 + dy * c0
        self.th = ang_wrap(raw_th - self.initial_th)

    def imu_cb(self, msg: Imu):
        """Advance to the next table when the customer taps the robot (IMU jerk spike)."""
        if self.state != "SERVING":
            return
        if time.time() - self.serve_start_time < self.bump_cooldown:
            return
        ax = msg.linear_acceleration.x
        ay = msg.linear_acceleration.y
        if math.hypot(ax, ay) > self.bump_threshold:
            self.get_logger().info(f"Tap detected — moving to next waypoint.")
            self.pop_next_goal()

    # -----------------------------------------------------------------------
    # TSP solver
    # -----------------------------------------------------------------------

    def get_user_input(self):
        print(f"\nAvailable tables: {list(TABLE_LOCATIONS.keys())}")
        while True:
            try:
                raw = input(">> Enter table numbers (e.g. '1 3 6'): ").strip()
                if not raw:
                    continue
                ids = [int(t) for t in raw.split() if int(t) in TABLE_LOCATIONS]
                if not ids:
                    continue
                self.solve_tsp(ids)
                self.pop_next_goal()
                break
            except ValueError:
                print("Invalid input — enter space-separated table numbers.")

    def solve_tsp(self, table_ids: list):
        """
        Brute-force TSP over the selected tables.
        With at most 6 tables there are at most 720 permutations, so this is instant.
        Prints a ranked table of all routes and selects the shortest one.
        """
        origin = (0.0, 0.0)
        routes = []

        for perm in itertools.permutations(table_ids):
            total = 0.0
            cur   = origin
            for tid in perm:
                tx, ty = TABLE_LOCATIONS[tid]
                total += math.hypot(tx - cur[0], ty - cur[1])
                cur = (tx, ty)
            total += math.hypot(cur[0] - origin[0], cur[1] - origin[1])
            routes.append((total, perm))

        routes.sort(key=lambda x: x[0])

        print(f"\n{'='*60}")
        print(f"  TSP ANALYSIS — {len(routes)} routes evaluated")
        print(f"{'='*60}")
        print(f"{'Rank':<5} | {'Distance':>9} | Path")
        print(f"{'-'*5}-+-{'-'*9}-+-{'-'*38}")
        for i, (dist, route) in enumerate(routes):
            tag   = "BEST" if i == 0 else f"{i+1}"
            seq   = " -> ".join(str(r) for r in route)
            print(f"{tag:<5} | {dist:7.2f} m | Kitchen -> {seq} -> Kitchen")
        print(f"{'='*60}\n")

        best_dist, best_route = routes[0]
        print(f"Selected: {list(best_route)}  ({best_dist:.2f} m)")

        self.path_queue = []
        for tid in best_route:
            x, y = TABLE_LOCATIONS[tid]
            self.path_queue.append((x, y, tid))
        self.path_queue.append((0.0, 0.0, "HOME"))

    def pop_next_goal(self):
        self.bypass_state = "NONE"
        self.bypass_dir   = 0
        self.clear_count  = 0

        if self.path_queue:
            gx, gy, tid = self.path_queue.pop(0)
            self.current_goal     = (gx, gy)
            self.current_table_id = tid
            self.state            = "MOVING"
            if tid == "HOME":
                self.get_logger().info("Returning to kitchen...")
            else:
                self.get_logger().info(f"Heading to Table {tid}  ({gx:.1f}, {gy:.1f})")
        else:
            self.state        = "FINISHED"
            self.current_goal = None
            self.get_logger().info("Mission complete.")

    # -----------------------------------------------------------------------
    # LiDAR helpers
    # -----------------------------------------------------------------------

    def _win_min(self, a0: int, a1: int) -> float:
        n = len(self.last_scan)
        a0 = max(0, min(n - 1, a0))
        a1 = max(0, min(n - 1, a1))
        if a1 < a0:
            a0, a1 = a1, a0
        return min(self.last_scan[a0:a1 + 1]) if a1 >= a0 else self.range_cap

    def _win_avg(self, a0: int, a1: int) -> float:
        n = len(self.last_scan)
        a0 = max(0, min(n - 1, a0))
        a1 = max(0, min(n - 1, a1))
        if a1 < a0:
            a0, a1 = a1, a0
        win = self.last_scan[a0:a1 + 1]
        return sum(win) / len(win) if win else self.range_cap

    def _choose_bypass_dir(self) -> int:
        """Return +1 (left) or -1 (right) based on which diagonal has more free space."""
        dw = self.diag_window
        fr = self._win_avg(self.fr_center - dw, self.fr_center + dw)
        fl = self._win_avg(self.fl_center - dw, self.fl_center + dw)
        prefer_left = fl > fr
        # Hysteresis: don't switch sides unless the other side is meaningfully clearer
        if prefer_left and fr * self.turn_hysteresis_ratio > fl:
            prefer_left = False
        elif not prefer_left and fl * self.turn_hysteresis_ratio > fr:
            prefer_left = True
        return +1 if prefer_left else -1

    # -----------------------------------------------------------------------
    # Control loop
    # -----------------------------------------------------------------------

    def control_loop(self):
        if not self.initialized or not self.have_scan:
            return

        # SERVING: stopped at a table, waiting for tap
        if self.state == "SERVING":
            self.pub_cmd.publish(Twist())
            return

        if self.state != "MOVING" or self.current_goal is None:
            return

        gx, gy = self.current_goal
        dx   = gx - self.x
        dy   = gy - self.y
        dist = math.hypot(dx, dy)

        # Arrival check
        if dist < self.dist_tol:
            self.pub_cmd.publish(Twist())
            tid = self.current_table_id
            if tid == "HOME":
                self.get_logger().info("Arrived at kitchen. Mission loop closed.")
                self.state = "FINISHED"
            else:
                self.get_logger().info(f"Arrived at Table {tid}. Waiting for tap...")
                self.state            = "SERVING"
                self.serve_start_time = time.time()
            return

        # Front obstacle check
        f0, f1     = self.front_narrow
        front_min  = self._win_min(f0, f1)
        if dist < self.docking_ignore_dist:
            # Suppress obstacle check when nearly docked — avoids false triggers
            front_min = self.clear_dist + 1.0

        # Run BYPASS if active or newly triggered
        if self.bypass_state != "NONE":
            v, w = self._run_bypass(front_min)
            self._publish(v, w)
            return

        if front_min < self.block_dist:
            self.bypass_dir       = self._choose_bypass_dir()
            self.bypass_state     = "TURN"
            self.bypass_yaw_start = self.th
            self.clear_count      = 0
            v, w = self._run_bypass(front_min)
            self._publish(v, w)
            return

        # Go-to-Goal
        theta_goal = math.atan2(dy, dx)
        e_theta    = ang_diff(theta_goal, self.th)
        v = min(self.v_max, self.Kv * dist)
        w = max(-self.w_max, min(self.w_max, self.Kg * e_theta))
        if abs(e_theta) > self.rotate_only_thresh:
            v = 0.0
        self._publish(v, w)

    def _run_bypass(self, front_min: float):
        """
        Two-state obstacle bypass:
          TURN    — rotate toward the clearer side until bypass_turn_angle is reached
          FORWARD — drive forward with a gentle arc; re-enter TURN if blocked again

        Exits after clear_count_needed consecutive cycles with front_min > clear_dist.
        """
        now = time.time()

        if front_min > self.clear_dist:
            self.clear_count += 1
        else:
            self.clear_count = 0

        if self.clear_count >= self.clear_count_needed:
            self.bypass_state = "NONE"
            self.clear_count  = 0
            return 0.10, 0.0

        if self.bypass_state == "TURN":
            delta = ang_diff(self.th, self.bypass_yaw_start)
            if abs(delta) >= self.bypass_turn_angle:
                self.bypass_state           = "FORWARD"
                self.bypass_forward_start_t = now
                return self.bypass_forward_v, self.bypass_dir * self.bypass_forward_w
            return 0.0, self.bypass_dir * self.bypass_turn_w

        if self.bypass_state == "FORWARD":
            if (now - self.bypass_forward_start_t) >= self.bypass_forward_time:
                if front_min < self.clear_dist:
                    self.bypass_state     = "TURN"
                    self.bypass_yaw_start = self.th
                    return 0.0, self.bypass_dir * self.bypass_turn_w
            return self.bypass_forward_v, self.bypass_dir * self.bypass_forward_w

        return 0.0, 0.0

    def _publish(self, v: float, w: float):
        cmd = Twist()
        cmd.linear.x  = float(max(0.0, min(self.v_max, v)))
        cmd.angular.z = float(max(-self.w_max, min(self.w_max, w)))
        self.pub_cmd.publish(cmd)


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------

def main():
    rclpy.init()
    node = TspServingRobot()

    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    print("\n[Init] Keep the robot still while the origin is being set.")
    while rclpy.ok() and not node.initialized:
        time.sleep(0.5)
        print("  Waiting for odometry...")

    print("\nReady. Origin locked.")
    node.get_user_input()

    try:
        while rclpy.ok():
            time.sleep(1.0)
    except KeyboardInterrupt:
        pass

    node.pub_cmd.publish(Twist())
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
