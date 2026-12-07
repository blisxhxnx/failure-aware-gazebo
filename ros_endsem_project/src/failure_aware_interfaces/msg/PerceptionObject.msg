# Estimated perception object representation
string id
string label
geometry_msgs/PoseStamped pose
geometry_msgs/Vector3 dimensions
geometry_msgs/Vector3 linear_velocity
float64 confidence
bool is_target
bool is_obstacle
bool is_occluded
# --- appended fields (v1.1) ---
string object_class            # cube / cylinder / block / plate / pillar
uint8 STATUS_TENTATIVE=0
uint8 STATUS_TRACKED=1
uint8 STATUS_OCCLUDED=2
uint8 STATUS_LOST=3
uint8 STATUS_HELD=4
uint8 detection_status
uint32 pixel_area
builtin_interfaces/Time last_seen
