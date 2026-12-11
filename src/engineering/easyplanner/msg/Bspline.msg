# Geometric reference only; no flight command. All points use header.frame_id.
std_msgs/Header header
int32 order
int64 traj_id
builtin_interfaces/Time start_time
float64[] knots
geometry_msgs/Point[] pos_pts
# Zero for preview; otherwise the generic Offboard reference-time epoch.
builtin_interfaces/Time execution_epoch
bool final_segment
