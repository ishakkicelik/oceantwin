# Profile of an acoustic Doppler current profiler
std_msgs/Header header
bool upward                          # false: the cells lie below the sensor
float64[] distance                   # vertical distance from the sensor to the middle of each cell in m
geometry_msgs/Vector3[] velocity     # of the water relative to the vehicle in the axes of base_link in m/s, NaN without data
float64[] error_velocity             # difference between the two pairs of beams in m/s, large where the flow is not uniform
