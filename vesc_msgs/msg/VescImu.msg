# IMU of the VESC, in the units of its firmware. sensor_msgs/Imu has ROS units.

geometry_msgs/Vector3  ypr                  # x: roll, y: pitch, z: yaw, in deg
geometry_msgs/Vector3  linear_acceleration  # g
geometry_msgs/Vector3  angular_velocity     # deg/s

geometry_msgs/Vector3  compass
geometry_msgs/Quaternion orientation

