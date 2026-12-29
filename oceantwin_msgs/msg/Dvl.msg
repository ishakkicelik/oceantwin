# Bottom track of a Doppler velocity log
std_msgs/Header header
geometry_msgs/Vector3 velocity       # over ground in the axes of base_link in m/s
float64[9] velocity_covariance
float64 altitude                     # m above the seabed
