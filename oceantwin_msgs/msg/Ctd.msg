# Conductivity, temperature and depth probe. Salinity, sound speed and density are computed from the first three.
std_msgs/Header header
float64 temperature     # deg C
float64 conductivity    # S/m
float64 pressure        # dbar, without the air pressure, about 1 for each meter of depth
float64 salinity        # practical salinity
float64 sound_speed     # m/s
float64 density         # kg/m^3
