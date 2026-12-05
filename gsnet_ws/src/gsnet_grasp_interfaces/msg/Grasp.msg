# One 6-DoF parallel-jaw grasp.
# pose: the tool (TCP) pose the gripper should reach, already converted to the
#       MoveIt convention: +Z = approach direction, +Y = finger closing direction.
geometry_msgs/PoseStamped pose
float32 width   # opening width predicted by the network [m]
float32 depth   # insertion depth predicted by the network [m]
float32 score   # network confidence, higher is better
