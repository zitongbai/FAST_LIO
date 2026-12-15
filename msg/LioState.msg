# Scan-end corrected IMU state. Orientation maps child axes to header axes.
std_msgs/Header header
string child_frame_id
geometry_msgs/Point position
geometry_msgs/Quaternion orientation
geometry_msgs/Vector3 velocity_world
# Biases in IMU axes (rad/s and m/s^2).
geometry_msgs/Vector3 gyro_bias
geometry_msgs/Vector3 accel_bias
geometry_msgs/Vector3 gravity_world
# Specific force in SI = raw acceleration * acceleration_scale - accel_bias.
float64 acceleration_scale
