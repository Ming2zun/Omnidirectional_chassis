# CottonSim RTK-assisted KISS-ICP

Vendored KISS-ICP core (snapshot reference `1ffa7d7512f10bfc8b1185095011fa31184019e3`, including its existing PosePrior changes). The wrapper is specific to CottonSim and consumes standard ROS messages only. Upstream: https://github.com/PRBonn/kiss-icp. MIT license retained in `vendor/KISS-ICP-LICENSE` and source headers.

Sophus and robin-map headers copied from the same dependency snapshot; licenses retained alongside them. Build uses system Eigen3, TBB, fmt, nlohmann-json and ROS 2. No dependency on that workspace's build/install directories and no runtime source of its ROS overlay.

Input: `/sim/lidar/points`, `/sim/rtk/odom`, `/sim/config`, `/sim/status`. Point clouds and RTK must match within 25 ms and be less than 500 ms old. Missing RTK stops map updates; it does not silently switch to ground truth. No IMU or image fusion in this backend.

The scanner is an instantaneous snapshot, so deskew is disabled. Sensor mounting translation/yaw is read from the simulator config and applied before registration. The local modified KISS pipeline uses RTK as the initial guess and bounds planar ICP corrections (0.2 weight, at most 0.06 m and 0.007 rad after weighting). This is RTK-assisted registration/local mapping, not independent GNSS-denied SLAM. There is no loop closure or global pose graph.

`/sim/slam/odom` is `nav_msgs/Odometry` in `map`, child `slam_base_link`; only pose is estimated (twist covariance marks it unavailable). `/sim/slam/registered_points` is the transformed current scan; `/sim/slam/local_map` is the rolling voxel map, published at 1 Hz. Both contain coordinates actually transformed into `map`, not just a changed frame name. Voxel size 0.25 m, rolling range 32 m, two worker threads. `/sim/slam/path` retains at most 5000 poses. Reset clears the registration map/history. RTK owns the vehicle TF and navigation pose; ICP publishes no competing base_link TF.
