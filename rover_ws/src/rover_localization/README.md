# Simulated GNSS correction

Run `ros2 launch rover_navigation fastlio_obstacle_gnss.launch.py` after building
the workspace. The original `fastlio_obstacle.launch.py` is the local odometry
baseline. The GNSS variant keeps FAST-LIO's `odom → camera_init → body →
base_link` chain and adds one global EKF that publishes `map → odom`.

Gazebo's NavSat sensor publishes `/gnss/fix` at 1 Hz. Its WGS84 origin is
38.406000° N, 110.792000° W, elevation 0 m in `obstacle_course.sdf`.
The antenna is coincident with `base_link`; both origin and mount are simulation
placeholders. The rover starts at zero yaw in an ENU world. Thus FAST-LIO's
startup yaw is assumed Earth aligned, and `navsat_transform_node` uses odometry
yaw with a zero offset. This assumption is **not** a hardware heading solution.
Hardware use needs a surveyed datum, measured antenna mount and receiver
covariance, and a validated Earth referenced heading source.

`covariance_adapter.py` validates frames and timestamps, and supplies covariance
floors when the source omits them: FAST-LIO position 0.04 m², yaw 0.01 rad²,
and simulated GNSS horizontal position 1 m². These are simulation assumptions,
not calibrated uncertainties. Inspect `/gnss/fix`, `/localization/gnss_fix`,
`/localization/fastlio_odom`, `/odometry/gps`, and
`/localization/global_odom` before interpreting the fused estimate.

In RViz, set a goal in `map` beyond the box. Verify `map → odom` has exactly
one publisher (`ekf_global`), while FAST-LIO still owns the moving
`camera_init → body` edge. Check local `/odom` and wheel commands for jumps.
For loss testing, pause or disable the NavSat sensor; global corrections should
stop while local odometry remains live. For noise testing, increase the NavSat
sensor's Gaussian standard deviation in the URDF and compare global and local
poses. The existing obstacle launch remains the regression check.
