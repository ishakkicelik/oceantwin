[Manual](README.md) · [OceanTwin](../README.md)

# Cameras and image processing

Every vehicle has a camera in Gazebo, with the topics `/rov/camera` and `/rov/camera_info`. Change it or add another one, and set the lamps, in the scenario:

```yaml
vehicles:
  - name: rov
    model: bluerov2_heavy
    sensors:
      camera: {width: 1280, height: 720, fov: 70, rate: 20, noise: 0.01}
      camera_down: {position: [0.12, 0, 0.16], tilt: 90}
    lamps: {lumens: 3000}     # false switches them off
```

OceanTwin also knows where vehicles, buoys and lighthouses are in the picture. So you can train a detector, or count how often it is right, without drawing boxes by hand. [examples/find_buoys.py](../examples/find_buoys.py) is a complete ROS 2 node that does this.

The camera sets its own exposure and part of its white balance. Below the water `view: {white_balance: 0}` shows the colors as they are, `1` makes a white plate at 2 m grey.
