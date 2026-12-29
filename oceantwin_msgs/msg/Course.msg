# Keep a direction at a speed. Angles are nautical: 0 is north, pi/2 is east.
std_msgs/Header header
float64 direction       # rad
float64 speed           # m/s, 0 takes the cruise speed of the vehicle
float64 depth           # m below the surface, used by underwater vehicles
bool over_ground false  # true: correct the heading for the drift by current and wind
