# Output of the Reliability-Aware Localization Supervisor.

uint8 STATE_EXCELLENT = 0
uint8 STATE_HEALTHY   = 1
uint8 STATE_DEGRADED  = 2
uint8 STATE_CRITICAL  = 3
uint8 STATE_LOST      = 4

std_msgs/Header header

float32 score                    # fused health, [0,1]
uint8 state                      # one of STATE_*
string state_name
string reason

# Normalised sub-scores, exposed for plotting and debugging.
float32 score_lidar
float32 score_imu
float32 score_gnss
float32 score_slip
float32 score_covariance
float32 score_map

# Behavioural envelope derived from the health score.
float32 speed_scale
bool pause_mission
bool trigger_relocalization
bool safe_stop
bool request_assistance
