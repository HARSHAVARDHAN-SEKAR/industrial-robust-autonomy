# Crop-row perception output (agricultural profile).

std_msgs/Header header

bool valid
float32 left_offset          # m, lateral distance to the left row (+left)
float32 right_offset         # m, lateral distance to the right row
float32 cross_track_error    # m, +ve when the centreline is to the robot's left
float32 heading_error        # rad
float32 confidence           # [0,1]
int32 current_row
int32 rows_total
