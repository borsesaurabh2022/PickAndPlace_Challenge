# One detected part: where the camera saw it and where the robot picks it

int32 part_id

# camera image: centre in pixels, angle of the long side vs. the u-axis in degrees (-90, 90],
# positive = clockwise on screen
float64 u
float64 v
float64 angle_deg

# robot base frame (m): tool pointing straight down, turned by the part's yaw
geometry_msgs/Pose pick
geometry_msgs/Pose approach
bool in_calibrated_area
