std_msgs/Header header
string mode                  # idle, hold, go_to, follow, heading, course, velocity or actuators
bool finished
uint32 waypoint
float64 cross_track_error    # m
float64 distance_to_go       # m
