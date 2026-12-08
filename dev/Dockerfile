FROM ros:jazzy-ros-base

COPY install-deps.sh /tmp/install-deps.sh
RUN bash /tmp/install-deps.sh \
    && apt-get install -y --no-install-recommends \
       xvfb x11vnc novnc websockify openbox xterm x11-utils \
       mesa-utils imagemagick \
    && rm -rf /var/lib/apt/lists/* /tmp/install-deps.sh

ENV DISPLAY=:1 \
    QT_X11_NO_MITSHM=1 \
    LIBGL_ALWAYS_SOFTWARE=1 \
    TURTLEBOT3_MODEL=burger \
    RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
RUN mkdir -p /root/robot_navigation/colcon_ws/src \
    && printf '\nsource /opt/ros/jazzy/setup.bash\n' >> /root/.bashrc
COPY desktop.sh /usr/local/bin/robotics-desktop
WORKDIR /root/robot_navigation/colcon_ws
CMD ["bash", "/usr/local/bin/robotics-desktop"]
