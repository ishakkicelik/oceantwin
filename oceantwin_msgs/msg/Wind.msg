# Wind as the moving vehicle feels it (apparent wind)
std_msgs/Header header
geometry_msgs/Vector3 velocity       # of the air relative to the vehicle in the axes of base_link in m/s
float64 speed                        # horizontal, m/s
float64 direction                    # rad, where the wind comes from: 0 is the bow, positive to starboard
float64 height                       # of the sensor above the mean water level in m
