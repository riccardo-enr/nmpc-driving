# Predictions for all obstacles; extra obstacles beyond the solver's
# max_obstacles are ignored.
# Circle k of each prediction is at header.stamp + k * dt, on the odom clock;
# nmpc_node resamples it to the odom stamp (#23). A zero stamp: used as is.
std_msgs/Header header
ObstaclePrediction[] obstacles
