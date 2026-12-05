# Reference trajectory for the NMPC: horizon + 1 points, point k is the
# reference at header.stamp + k * dt (dt = MPC step, 0.05 s). header.stamp is
# the time of the state the reference was planned from, on the odom clock;
# nmpc_node resamples it to the odom stamp (#21). A zero stamp: used as is.
std_msgs/Header header
ReferencePoint[] points
