# Two images from one file, built in the main folder of the repository:
#   docker build -f docker/Dockerfile --target core -t oceantwin:core .     simulator, viewer and tests, without ROS
#   docker build -f docker/Dockerfile --target ros  -t oceantwin:ros  .     ROS 2 Jazzy and Gazebo Harmonic

FROM python:3.12-slim AS core
ENV OPENBLAS_NUM_THREADS=1
COPY oceantwin_core /src/oceantwin_core
COPY examples /src/examples
RUN pip install --no-cache-dir "/src/oceantwin_core[test]"
WORKDIR /work
CMD ["oceantwin", "list"]

FROM ros:jazzy AS ros
SHELL ["/bin/bash", "-c"]
ENV OPENBLAS_NUM_THREADS=1
WORKDIR /ws
# The package files first: the long installation runs again only when they change
COPY oceantwin_core/package.xml src/oceantwin_core/package.xml
COPY oceantwin_msgs/package.xml src/oceantwin_msgs/package.xml
COPY oceantwin_ros/package.xml src/oceantwin_ros/package.xml
COPY oceantwin_gazebo/package.xml src/oceantwin_gazebo/package.xml
RUN apt-get update && rosdep update && rosdep install --from-paths src --ignore-src -y && rm -rf /var/lib/apt/lists/*
COPY oceantwin_core src/oceantwin_core
COPY oceantwin_msgs src/oceantwin_msgs
COPY oceantwin_ros src/oceantwin_ros
COPY oceantwin_gazebo src/oceantwin_gazebo
COPY examples src/examples
COPY tools/check_gazebo.sh tools/check_gazebo.sh
RUN source /opt/ros/jazzy/setup.bash && colcon build && echo "source /ws/install/setup.bash" >> /root/.bashrc
COPY docker/entry.sh /entry.sh
ENTRYPOINT ["bash", "/entry.sh"]
CMD ["ros2", "launch", "oceantwin_ros", "sim.launch.py", "scenario:=wreck_search", "rviz:=false"]
