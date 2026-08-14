# Raw per-sensor quality signals produced by the localization node.
# Consumed by the localization health supervisor.

std_msgs/Header header

float32 lidar_match_score        # [0,1] likelihood-field scan match score
float32 lidar_valid_ratio        # [0,1] fraction of beams that returned
float32 imu_innovation           # normalised heading innovation, in sigmas
float32 gnss_covariance          # m^2, 0 when GNSS is not used
bool gnss_expected               # true for the outdoor / agricultural profile
bool gnss_available
float32 wheel_slip               # [0,1]
float32 pose_covariance_trace    # m^2 + rad^2, from the EKF
float32 map_consistency          # [0,1]
float32 loop_closure_quality     # [0,1]
float32 seconds_since_correction
