FROM ros:humble

WORKDIR /root/ros2_ws

COPY src /root/ros2_ws/src

RUN apt-get update && apt-get install -y python3-colcon-common-extensions \
    && rosdep update \
    && rosdep install --from-paths src --ignore-src -r -y \
    && . /opt/ros/humble/setup.sh \
    && colcon build

CMD ["bash"]