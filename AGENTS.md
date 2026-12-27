# sllidar_ros2

Follow [workspace rules](../AGENTS.md) and [CI](../docs/CI.md).
Vendored [Slamtec driver](README.md); keep the Thornbots diff small for upstream merges.

## Scope

Driver/SDK only. The robot launches `sllidar_node` directly from
`../thornbots_pkg/launch/auto.launch.py`; editing upstream launch files does
not change the robot. Frame/filter behavior belongs to `thornbots_pkg`,
scan odometry to `rf2o_laser_odometry`.
Container hotplug rules live in `../isaac_ros_common/docker/udev_rules/98-rplidar.rules`;
`scripts/rplidar.rules` is host-only. Intentional upstream diffs: A2M8
`scan_mode` Boost, that udev rule, `create_udev_rules.sh`'s package name,
lint/test-only CMake and `package.xml` edits, and `sllidar_node.cpp` keeping
the compensated grid on empty sweeps, exiting when the scan cannot start or
scans stop arriving, taking `scan_time` from the sample count, and the opt-in
[first-sample stamp](README.md#scan-stamp). `test/` is ours: it runs the node
against a scripted driver.

## Open

Serial enumeration and scan acceptance: [ROADMAP](../docs/ROADMAP.md#later-needs-a-robot).
