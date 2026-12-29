# One ping of a side-scan sonar. The echo is corrected for the distance.
std_msgs/Header header
float32 altitude                     # m above the seabed
float32 cell                         # length of a cell in m. Cell i reaches from i * cell to (i + 1) * cell
float32[] port                       # dB
float32[] starboard                  # dB
