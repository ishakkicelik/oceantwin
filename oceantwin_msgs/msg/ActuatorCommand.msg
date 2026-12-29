# Direct commands for the thrusters, propellers and rudders of one vehicle.
# The autopilot is off as long as these messages arrive. After 1 s without a message all actuators stop.
std_msgs/Header header
string[] names      # empty: the order of the topic actuator_states
float64[] values    # thrusters of an ROV in N, propellers in rad/s or rpm, rudders in rad: see the name
