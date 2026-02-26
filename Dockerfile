# syntax=docker/dockerfile:1
FROM ghcr.io/metrolla-inc/core_system:v0.1.14-ros2

ENV DEBIAN_FRONTEND=noninteractive \
    PYTHONDONTWRITEBYTECODE=1 \
    PYTHONUNBUFFERED=1 \
    PIP_NO_CACHE_DIR=1 \
    ROS_LOG_DIR=/var/log/ros2

COPY . /opt/metrolla/tf_translator
WORKDIR /opt/metrolla/tf_translator

RUN bash -c "source /opt/ros/jazzy/setup.bash && colcon build --symlink-install"

COPY entrypoint.sh /usr/local/bin/entrypoint.sh
RUN chmod +x /usr/local/bin/entrypoint.sh

ENTRYPOINT ["entrypoint.sh"]
CMD ["bash"]
