# Distances to transponders at known places (long baseline). They use the sound speed that the user assumed.
std_msgs/Header header
int32[] transponder                  # number in the list of the settings, from 0
geometry_msgs/Point[] position       # of the transponders in the frame map
float64[] range                      # m
float64[] sigma                      # m
