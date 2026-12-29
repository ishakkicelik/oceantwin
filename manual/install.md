[Manual](README.md) · [OceanTwin](../README.md)

# Installation

## Windows and Linux, without ROS

Open a terminal and type:

```
pip install https://github.com/ishakkicelik/oceantwin/releases/download/v0.1.0/oceantwin_core-0.1.0-py3-none-any.whl
oceantwin view rov_inspection
```

The first line downloads 26 MB from the [releases](https://github.com/ishakkicelik/oceantwin/releases).

The first dive is computed in about five seconds and opens in the browser. To read or change the code, take the whole repository instead:

```
git clone https://github.com/ishakkicelik/oceantwin
cd oceantwin
pip install -e oceantwin_core
oceantwin view harbor_passage      # run a scenario and open it in the browser
oceantwin edit my_harbor.yaml      # draw your own scene on a chart
oceantwin run rov_thruster_failure # run and print the results
oceantwin benchmark --seeds 5      # many runs in parallel
oceantwin list                     # all vehicles and scenarios
```

When Windows does not find `oceantwin`, write `python -m oceantwin_core` instead. Ubuntu 24.04 asks for an environment first: `python3 -m venv ~/ocean`, then `source ~/ocean/bin/activate`. Scenes with a coast, walls or many vehicles need more time, because every wave is followed: `harbor_passage` took us 95 s for 240 s of sailing, on a laptop with an i7-14650HX.

## ROS 2 and Gazebo

With ROS 2 Jazzy and Gazebo Harmonic, in the same folder in Ubuntu 24.04 (`sudo bash tools/install_ubuntu.sh` installs both):

```
source /opt/ros/jazzy/setup.bash
colcon build
source install/setup.bash
ros2 launch oceantwin_ros sim.launch.py scenario:=fleet                 # simulator and RViz
ros2 launch oceantwin_gazebo gazebo.launch.py scenario:=narrow_channel  # simulator and Gazebo
```

A scene needs about half a minute until the first camera picture (measured with an RTX 5060 laptop and WSL 2). OceanTwin keeps what it calculated for a place in `~/.cache/oceantwin`, up to 2 GB, so the next start is faster. `OCEANTWIN_CACHE` names another folder, or `off`.

## Docker

With Docker nothing else has to be installed. The [Dockerfile](../docker/Dockerfile) has two images, one without ROS (0.9 GB) and one with ROS 2 and Gazebo (4.6 GB):

```
docker build -f docker/Dockerfile --target core -t oceantwin:core .
docker run --rm -v "$PWD:/work" oceantwin:core oceantwin view rov_inspection --no-browser   # writes rov_inspection.html here

docker build -f docker/Dockerfile --target ros -t oceantwin:ros .
docker run --rm -it oceantwin:ros                                                            # simulator with ROS 2 topics
```

We built both in Ubuntu 24.04 and ran their tests in them. The windows of RViz and Gazebo need a screen, which a container does not have by itself.
