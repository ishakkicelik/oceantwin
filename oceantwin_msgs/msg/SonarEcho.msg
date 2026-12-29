# One ping of an imaging sonar. The echo is corrected for the distance.
std_msgs/Header header
float32 cell                         # length of a cell in m. Cell i reaches from i * cell to (i + 1) * cell
float32[] angle                      # of each beam in rad, positive to port
float32[] echo                       # dB, all beams of the first cell, then of the next one
