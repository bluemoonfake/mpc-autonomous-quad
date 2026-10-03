#vector state & input
std_msgs/Header header
# Raw PX4 sample times (microseconds, boot or synchronized epoch domain).
uint64 position_timestamp_sample_us
uint64 attitude_timestamp_sample_us
uint64 angular_velocity_timestamp_sample_us
float64[3] position
float64[3] velocity
float64[3] acceleration
float64[4] attitude
float64 yaw
bool valid
bool position_valid
bool velocity_valid
bool acceleration_valid
bool attitude_valid
bool heading_valid
bool control_ready
