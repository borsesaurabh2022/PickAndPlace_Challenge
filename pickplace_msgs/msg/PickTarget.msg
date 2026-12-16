# One part as the robot picks it, together with the detection it comes from

pickplace_msgs/DetectedPart detection

# robot base frame (m): tool pointing straight down, turned by the part's yaw
geometry_msgs/Pose pick
geometry_msgs/Pose approach      # straight above the pick pose
bool in_calibrated_area          # false: the pose is extrapolated beyond the calibration points
