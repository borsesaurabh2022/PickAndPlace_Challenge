# An alarm for the operator, published by the cycle on the topic "alarm"

std_msgs/Header header
uint16 code                  # one of pickplace_msgs/ErrorCodes
int32 part_id                # the part concerned, 0 if none
string message
