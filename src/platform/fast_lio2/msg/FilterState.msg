# One post-LiDAR-update snapshot. Native IMU pose and velocity are in camera_init;
# gravity is in camera_init (m/s^2), biases are in the internal IMU axes (SI).
nav_msgs/Odometry odometry
geometry_msgs/Vector3 velocity
geometry_msgs/Vector3 gravity
geometry_msgs/Vector3 accel_bias
geometry_msgs/Vector3 gyro_bias
