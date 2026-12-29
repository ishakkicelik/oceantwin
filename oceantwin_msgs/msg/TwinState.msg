# What the digital twin has found out about the vehicle
std_msgs/Header header
geometry_msgs/Vector3 current        # water current in the map frame in m/s
geometry_msgs/Vector3 current_sigma
float64 extra_weight                 # N, positive when the vehicle is heavier than the model
string[] actuators
float64[] loss                       # 0 is healthy, 1 has no effect
float64[] loss_sigma
string[] faulty                      # actuators with a confirmed loss
