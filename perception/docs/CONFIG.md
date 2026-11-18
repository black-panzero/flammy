# Engine configuration (`px_engine_create` JSON)

All keys are optional. Units are metres, radians and seconds.

```json
{
  "world_id": "living-room",
  "calibration_id": "pixel7_rear_v1",
  "clock_domain": "host_monotonic",
  "seed": 1,
  "camera":   {"height_m": 0.30, "pitch_down_rad": 0.5},
  "mount":    {"yaw_rad": 0.0, "lens_forward_m": 0.0},
  "robot":    {"id": "flamy_shell", "radius_m": 0.12, "inflation_m": 0.25, "height_m": 0.35,
               "max_v": 0.15, "max_w": 1.0, "accel": 0.3, "w_accel": 3.0,
               "stop_distance_m": 0.25, "goal_tolerance_m": 0.15},
  "map":      {"resolution_m": 0.05, "max_range_m": 3.0},
  "features": {"max": 500, "fast_threshold": 18, "cell_px": 32},
  "odometry": {"source": "auto", "gyro_weight": 0.6, "min_inliers": 12},
  "keyframe": {"distance_m": 0.20, "angle_rad": 0.30},
  "loop":     {"enabled": true, "radius_m": 1.5, "min_inliers": 25},
  "attitude": {"visual": true},
  "floor":    {"cell_px": 8, "k": 3.0, "strip_rows": 3, "tol_y": 22, "tol_t": 35, "tol_c": 9},
  "external_world_up": "y"
}
```

- `camera.height_m` and `pitch_down_rad` are used when a frame carries no camera height or no
  gravity (a PC camera without an IMU). A phone passes both per frame.
- `mount.yaw_rad = pi` means the camera looks backward on the robot (Flamy with the screen
  forward). The engine then plans camera-first and flips the sign of `v` for base_link.
- `odometry.source`:
  - `visual`: camera + gyro only.
  - `external`: platform VIO (ARKit or ARCore) drives odometry.
  - `auto`: external when it is fresh and tracking, else visual.
- `attitude.visual`: when a frame has no IMU gravity, estimate tilt and roll from vertical edges
  (else the fixed mount pitch). The status reports the source: `imu`, `visual_vertical_edges`,
  `visual_hold` or `config_pitch`.
- `floor.tol_t` is the tolerance on texture strength. Keep it loose, because texture changes with
  distance.
