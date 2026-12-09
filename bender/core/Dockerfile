ARG BASE_OS=ros:jazzy-ros-base
FROM ${BASE_OS}

ARG DEBIAN_FRONTEND=noninteractive

# Locale: declaring LANG is not enough, it has to be generated. MoveIt needs an English
# LC_NUMERIC (decimal point) to parse its configs.
RUN apt-get update && apt-get install -y --no-install-recommends locales && \
    locale-gen en_US.UTF-8 && update-locale LANG=en_US.UTF-8 LC_ALL=en_US.UTF-8 && \
    rm -rf /var/lib/apt/lists/*
ENV LANG=en_US.UTF-8 \
    LC_ALL=en_US.UTF-8 \
    LC_NUMERIC=en_US.UTF-8

RUN apt-get update && apt-get full-upgrade -y && \
    apt-get install -y --no-install-recommends \
        git wget openssh-server vim curl nano python3-pip \
        software-properties-common \
        doxygen \
        libboost-dev \
        ros-jazzy-rmw-cyclonedds-cpp \
        libnss-mdns \
        ros-jazzy-navigation2 \
        ros-jazzy-nav2-bringup \
        ros-jazzy-twist-mux \
        ros-jazzy-cartographer-ros \
        ros-jazzy-tf-transformations \
        ros-dev-tools \
        ros-jazzy-teleop-twist-joy \
        ros-jazzy-joy \
        ros-jazzy-joy-linux \
        ros-jazzy-dynamixel-sdk \
        ros-jazzy-moveit \
        # point cloud octomap (PointCloudOctomapUpdater), not included in ros-jazzy-moveit
        ros-jazzy-moveit-ros-perception \
        ros-jazzy-ros2-control \
        ros-jazzy-ros2-controllers \
        ros-jazzy-octomap-server \
        ros-jazzy-xacro \
        ros-jazzy-realsense2-camera \
        ros-jazzy-realsense2-description \
        # compressed pointcloud (draco/zstd/zlib) to send it over the network
        ros-jazzy-point-cloud-transport-plugins \
        ros-jazzy-usb-cam \
        ros-jazzy-moveit-py \
        ros-jazzy-gz-ros2-control \
        ros-jazzy-gz-ros2-control-demos \
        # camera on the compute: compressed images -> raw -> point cloud (bender_compute)
        ros-jazzy-depth-image-proc \
        ros-jazzy-image-transport-plugins \
        # CAN (NERO arm): candump/cansend, ip, and ethtool for agx_arm_ros/scripts
        can-utils iproute2 ethtool \
        libusb-1.0-0-dev && \
    rm -rf /var/lib/apt/lists/*


WORKDIR /home/bender_ws/src
RUN git clone https://github.com/reedhedges/AriaCoda.git && \
    git clone --recursive https://github.com/Hokuyo-aut/urg_node2.git && \
    git clone -b ros2 https://github.com/Slamtec/rplidar_ros.git && \
    git clone https://github.com/uchile-robotics/dynamixel_hardware_interface.git && \
    git clone -b ros2 --recurse-submodules https://github.com/agilexrobotics/agx_arm_ros.git && \
    # git clone https://github.com/ROBOTIS-GIT/dynamixel_interfaces.git && \
    # Uchile dependencies
    git clone -b feat-jazzy https://github.com/uchile-robotics/bender_bringup.git && \
    git clone -b bender-nero https://github.com/uchile-robotics/bender_core.git && \
    git clone https://github.com/uchile-robotics/uchile_common.git

RUN rm -rf /usr/lib/python3/dist-packages/psutil* /usr/lib/python3/dist-packages/setuptools*
# psutil: removed above, but the ros2 CLI needs it (ros2 topic/node/control)
# requests: sam3_segment_node and graspgen_pick_bridge_node talk HTTP to the servers
RUN pip install --upgrade --ignore-installed "setuptools<80" "numpy<2" psutil requests pyserial python-can "git+https://github.com/agilexrobotics/pyAgxArm.git" --break-system-packages

WORKDIR /home/bender_ws/src
RUN apt-get update && \
    (rosdep init || true) && rosdep update --rosdistro=jazzy && \
    rosdep install -i --from-paths . --rosdistro=jazzy -y --skip-keys="warehouse_ros_mongo" && \
    rm -rf /var/lib/apt/lists/*

RUN sed -i 's/params_ether.yaml/params_serial.yaml/' /home/bender_ws/src/urg_node2/launch/urg_node2.launch.py


WORKDIR /home/bender_ws/src/AriaCoda
RUN make -j$(nproc) && make install && cd .. && rm -rf AriaCoda

WORKDIR /home/bender_ws
RUN /bin/bash -c "source /opt/ros/jazzy/setup.bash && colcon build --symlink-install --packages-skip bender_manipulation odrive_hardware_interface"

RUN echo "source /opt/ros/jazzy/setup.bash" >> /root/.bashrc && \
    echo "source /home/bender_ws/install/setup.bash" >> /root/.bashrc && \
    echo "alias c='clear'" >> /root/.bashrc && \
    apt clean && rm -rf /var/lib/apt/lists/*


COPY config/cyclonedds.xml /


RUN echo "alias cumpile='colcon build --symlink-install'" >> /root/.bashrc

RUN sed -i 's/#PermitRootLogin .*/PermitRootLogin yes/' /etc/ssh/sshd_config && \
    echo "root:docker"|chpasswd

EXPOSE 22
ENTRYPOINT ["bash", "-c", "service ssh restart && exec bash"]
