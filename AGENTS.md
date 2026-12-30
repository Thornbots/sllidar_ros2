# sllidar_ros2

Follow [workspace rules](../AGENTS.md). A fork of Slamtec's driver.

- Keep our diff small so upstream merges stay easy, and don't reformat or comment Slamtec's code.
  Our changes are listed in [Thornbots usage](README.md#thornbots-usage).
- The robot does not use the launch files here. Frames and filtering belong to `thornbots_pkg`, scan
  odometry to `rf2o_laser_odometry`.
