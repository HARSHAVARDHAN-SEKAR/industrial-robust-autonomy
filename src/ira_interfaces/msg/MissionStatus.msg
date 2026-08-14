# High level mission telemetry -- this is what the dashboard renders.

uint8 STATE_INIT          = 0
uint8 STATE_PLANNING      = 1
uint8 STATE_COVERING      = 2
uint8 STATE_PAUSED_HEALTH = 3
uint8 STATE_RELOCALIZING  = 4
uint8 STATE_BLOCKED       = 5
uint8 STATE_TO_DOCK       = 6
uint8 STATE_DOCKING       = 7
uint8 STATE_CHARGING      = 8
uint8 STATE_RESUMING      = 9
uint8 STATE_RETRY_BLOCKED = 10
uint8 STATE_COMPLETE      = 11
uint8 STATE_SAFE_STOP     = 12

std_msgs/Header header

string mission_name
string profile                   # "cleaning" or "agriculture"
uint8 state
string state_name

float32 coverage_percent
float32 missed_percent
float32 overlap_percent
float32 distance_travelled       # m
float32 elapsed_seconds
float32 battery                  # [0,100]

uint32 lanes_total
uint32 lanes_completed
uint32 lanes_blocked
uint32 relocalizations
uint32 interventions
uint32 recoveries
uint32 dock_cycles

float32 localization_health
string status_text
