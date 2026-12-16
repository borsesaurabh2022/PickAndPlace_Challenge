# What the robot is doing, published continuously

std_msgs/Header header           # robot base frame
geometry_msgs/Pose tool_pose
bool moving
bool gripper_closed
bool holds_part
bool estop_active
bool reset_required              # motion stays disabled after an emergency stop until reset
