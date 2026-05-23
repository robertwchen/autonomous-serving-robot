# System Design

Technical notes on the autonomous serving robot. For the overview and demo, see the [README](../README.md).

---

## 1. Coordinate Frame

The robot's odometry topic (`/TTB04/odom`) reports poses in a global ROS world frame that shifts depending on where the robot booted. To keep table coordinates consistent across runs, the node locks an **origin on the first odometry message** and transforms all subsequent poses into a local frame:

```
dx = px - initial_x
dy = py - initial_y

x_local =  dx * cos(θ₀) + dy * sin(θ₀)
y_local = -dx * sin(θ₀) + dy * cos(θ₀)
θ_local = wrap(θ_raw - θ₀)
```

where `(initial_x, initial_y, θ₀)` is the pose at boot time. All table coordinates and the return goal `(0, 0)` are defined in this local frame, so the robot can always find its way home regardless of how it was physically placed at startup.

The robot should be stationary when the node starts — the first odometry reading is used as the reference, so any motion during init will corrupt the frame.

---

## 2. ROS2 Node Architecture

```
TspServingRobot (Node)
│
├── Subscriptions
│     ├── /TTB04/odom    (Odometry,  BEST_EFFORT | VOLATILE | depth 5)
│     ├── /TTB04/scan    (LaserScan, BEST_EFFORT | VOLATILE | depth 5)
│     └── /TTB04/imu     (Imu,       BEST_EFFORT | VOLATILE | depth 5)
│
├── Publisher
│     └── /TTB04/cmd_vel (Twist, depth 10)
│
└── Timer @ 20 Hz → control_loop()
```

The QoS profile uses `BEST_EFFORT` reliability and `VOLATILE` durability to match the sensor topics on the TurtleBot3. Using `RELIABLE` here causes the subscription to silently receive nothing because the sensor side doesn't offer it.

`rclpy.spin()` runs in a daemon thread so the main thread can block on `input()` for table selection without stalling the ROS executor.

---

## 3. TSP Route Planner

With at most 6 table locations there are at most 6! = 720 possible orderings. The planner evaluates all of them and picks the one with the minimum total Euclidean distance including the return leg to origin.

```python
for perm in itertools.permutations(table_ids):
    total = sum of segment distances from origin through perm back to origin
    routes.append((total, perm))
routes.sort(key=lambda x: x[0])
best = routes[0]
```

This guarantees the globally optimal route for the selected subset of tables. The output is a ranked print table (see `assets/tsp_route.png`) and a waypoint queue that the control loop drains.

The final entry in the queue is always `(0.0, 0.0, "HOME")` so the return-to-origin behavior is just a normal waypoint.

---

## 4. Go-to-Goal Controller

Proportional controller running at 20 Hz:

```
θ_goal = atan2(dy, dx)
e_θ    = wrap(θ_goal - θ_current)

v = clip(Kv * dist, 0, v_max)       # Kv = 0.25, v_max = 0.18 m/s
ω = clip(Kg * e_θ,  -ω_max, ω_max)  # Kg = 0.90, ω_max = 0.8 rad/s

if |e_θ| > 0.95 rad:  v = 0   # rotate in place for large heading errors
```

The robot slows linearly as it approaches the goal and rotates in place when the heading error exceeds ~54°. Arrival is declared at `dist < 0.20 m`.

---

## 5. LiDAR Preprocessing

Raw scan ranges are sanitized in `scan_cb()` before any obstacle logic runs:

- `NaN` and `inf` → replaced with `range_cap` (3.5 m)
- `r < 0.03 m` → replaced with `range_cap` (sub-3cm readings are sensor artifacts)
- `r > range_cap` → clamped to `range_cap`

Three windows are extracted from the sanitized scan on each control tick:

| Window | Indices | Purpose |
|--------|---------|---------|
| Front narrow | 180–360 | Trigger / clear obstacle check |
| Front-right diagonal | 155–245 (45-index half-window around index 200) | Choose bypass direction |
| Front-left diagonal  | 295–385 (45-index half-window around index 340) | Choose bypass direction |

The front narrow window uses `min()` for triggering (conservative — any close reading counts). The diagonal windows use `avg()` for direction selection (robust to single noisy readings).

---

## 6. BYPASS State Machine

```
                ┌──────────────────────────────────────┐
                │           NONE (normal GTG)           │
                └──────────────┬───────────────────────┘
                               │  front_min < block_dist (0.60 m)
                               ▼
                ┌──────────────────────────────────────┐
                │  TURN                                 │
                │  Rotate in place toward clearer side  │
                │  until |Δθ| ≥ 70°                    │
                └──────────────┬───────────────────────┘
                               │  angle reached
                               ▼
                ┌──────────────────────────────────────┐
                │  FORWARD                              │
                │  Drive forward with arc (v=0.12,      │
                │  ω=±0.35) for bypass_forward_time     │
                │  (1.3 s); re-enter TURN if blocked    │
                └──────────────┬───────────────────────┘
                               │  front clear for 6 consecutive cycles
                               ▼
                ┌──────────────────────────────────────┐
                │           NONE (resume GTG)           │
                └──────────────────────────────────────┘
```

**Direction selection** compares average free space in the front-left vs. front-right diagonal windows. A hysteresis ratio of 1.10 prevents the robot from switching sides when the difference is marginal — without this, the robot oscillates rapidly at the obstacle boundary.

**Clear count** requires 6 consecutive clean cycles before exiting BYPASS. This filters out momentary gaps in sensor data that would cause premature mode switches.

**Docking suppression**: when the robot is within 0.60 m of its current goal, the obstacle check is skipped. Without this, the robot triggers BYPASS on the table itself when pulling up to deliver.

---

## 7. IMU Tap Detection

After arriving at a table the robot enters SERVING state and publishes zero velocity. The IMU callback watches for a lateral acceleration spike:

```python
if state == "SERVING" and time_since_arrival > 1.5 s:
    if sqrt(ax² + ay²) > 1.0 m/s²:
        advance to next waypoint
```

The 1.5 s cooldown prevents the arrival stop itself from triggering the tap detection. The threshold of 1.0 m/s² is low enough to detect a light plate pickup but high enough to ignore normal IMU drift.

---

## 8. State Summary

| State | Description |
|-------|-------------|
| `IDLE` | Waiting for user input |
| `MOVING` | Navigating to current goal (GTG or BYPASS active) |
| `SERVING` | Stopped at table, waiting for tap |
| `FINISHED` | All waypoints exhausted |

---

## 9. Key Parameters

| Parameter | Value | Notes |
|-----------|-------|-------|
| `cmd_rate_hz` | 20 Hz | Control loop rate |
| `v_max` | 0.18 m/s | Max linear velocity |
| `w_max` | 0.8 rad/s | Max angular velocity |
| `Kv` | 0.25 | Linear proportional gain |
| `Kg` | 0.90 | Angular proportional gain |
| `dist_tol` | 0.20 m | Arrival tolerance |
| `block_dist` | 0.60 m | Front clearance to enter BYPASS |
| `clear_dist` | 0.70 m | Front clearance to exit BYPASS |
| `clear_count_needed` | 6 cycles | Consecutive clears to exit BYPASS |
| `bypass_turn_angle` | 70° | Rotation angle in TURN state |
| `bypass_forward_time` | 1.3 s | Drive duration in FORWARD state |
| `bump_threshold` | 1.0 m/s² | IMU jerk to register tap |
| `bump_cooldown` | 1.5 s | Ignore taps after arrival for this long |
