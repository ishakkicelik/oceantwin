[Manual](README.md) · [OceanTwin](../README.md)

# Fit the model to your own ROV

A model with the numbers of another vehicle is only a start. Record a dive with commands and velocity, then:

```bash
oceantwin identify dive.csv --model bluerov2_heavy                     # how well does the model predict my vehicle?
oceantwin identify dive.csv --model bluerov2_heavy --fit my_rov.yaml   # find better coefficients and write a new vehicle
```

The model starts from the measured state, gets the recorded commands and must predict the velocity one second later. The coefficients come from the first half of the recording, and the test uses the second half, which the search has never seen. Moves in all directions help: ahead, sideways, up and down, and turns. A file with other names, axes or units needs a short description, see `examples/columns_bluerov2.yaml`.

We tried it with recordings of a real BlueROV2 Heavy in a tank with a camera system ([bluerov2_dynamics](https://github.com/ViktorNfa/bluerov2_dynamics), MIT license). This is the error after one second in the unseen half of the liveliest one, 533 pieces:

| | surge (m/s) | sway (m/s) | heave (m/s) | roll (rad/s) | pitch (rad/s) | yaw (rad/s) |
|---|---|---|---|---|---|---|
| assuming that the velocity stays | 0.184 | 0.119 | 0.044 | 0.329 | 0.615 | 1.047 |
| model with published coefficients | 0.137 | 0.146 | 0.313 | 0.903 | 4.022 | 0.888 |
| model after `identify` | 0.084 | 0.061 | 0.047 | 0.161 | 0.268 | 0.321 |

So the published coefficients do not fit that vehicle well, above all in pitch. The recordings show about half of the thrust in the data sheet, and horizontal thrusters at the height of the center of gravity. In the two quieter recordings, where the velocity hardly changes, the new model is not better than the first line in all directions.
