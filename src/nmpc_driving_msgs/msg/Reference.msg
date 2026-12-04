# Reference trajectory for the NMPC: horizon + 1 points, point k is the
# reference k * dt after the solve (dt = MPC step, 0.05 s).
std_msgs/Header header
ReferencePoint[] points
