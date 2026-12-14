int32 order
int64 traj_id
builtin_interfaces/Time start_time
# The reference path generation. Lets the M20 bridge reject old commands.
builtin_interfaces/Time route_stamp

float64[] knots
geometry_msgs/Point[] pos_pts

float64[] yaw_pts
float64 yaw_dt
