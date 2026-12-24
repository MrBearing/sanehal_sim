ARG ROS_IMAGE=osrf/ros:jazzy-desktop@sha256:e1c05248ece3bc328386d0509a041a97a5de872a5606418118748875c539c66f
ARG VEHICLE_SOURCE=pinned
FROM ${ROS_IMAGE} AS dependencies
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    git build-essential cmake python3-colcon-common-extensions python3-vcstool \
    python3-pytest python3-numpy libapr1-dev libpcl-dev \
    ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
    ros-jazzy-xacro ros-jazzy-pcl-ros ros-jazzy-pcl-conversions \
    && rm -rf /var/lib/apt/lists/*
# FAST-LIO links Livox messages even though the simulated sensor is generic.
# Build its actual upstream dependency rather than installing a fake driver.
RUN git clone https://github.com/Livox-SDK/Livox-SDK2.git /tmp/livox-sdk \
    && cd /tmp/livox-sdk \
    && git checkout c0796f04c143143899c87a773d9f6b7136453c0b \
    && cmake -S . -B build -DCMAKE_BUILD_TYPE=Release \
    && cmake --build build --parallel 2 \
    && cmake --install build && ldconfig \
    && rm -rf /tmp/livox-sdk
WORKDIR /opt/slam_ws
COPY slam3d_depends.repos /tmp/slam3d_depends.repos
COPY docker/sim/fetch_sources.py /tmp/fetch_sources.py
RUN python3 /tmp/fetch_sources.py /tmp/slam3d_depends.repos src \
    && rmdir src/FAST_LIO_ROS2/include/ikd-Tree \
    && mv src/ikd-Tree src/FAST_LIO_ROS2/include/ikd-Tree \
    && cp src/livox_ros_driver2/package_ROS2.xml src/livox_ros_driver2/package.xml \
    && source /opt/ros/jazzy/setup.bash \
    && CMAKE_BUILD_PARALLEL_LEVEL=2 colcon build --merge-install --parallel-workers 1 \
       --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
       -DROS_EDITION=ROS2 -DDISTRO_ROS=jazzy \
    && rm -rf build log

FROM dependencies AS pinned
COPY vehicle.repos /tmp/sim/vehicle.repos
COPY docker/sim/fetch_sources.py /tmp/sim/docker/sim/fetch_sources.py
COPY scripts/sim/fetch_vehicle.sh /tmp/sim/scripts/sim/fetch_vehicle.sh
RUN /tmp/sim/scripts/sim/fetch_vehicle.sh src

FROM dependencies AS workspace
COPY --from=vehicle_model / src/sanehal_vehicle_description/

FROM ${VEHICLE_SOURCE}
COPY sanehal_sim src/sanehal_sim
COPY sanehal_slam3d src/sanehal_slam3d
RUN source /opt/ros/jazzy/setup.bash && source install/setup.bash \
    && colcon build --merge-install --packages-select \
       sanehal_vehicle_description sanehal_sim sanehal_slam3d \
       --cmake-args -DBUILD_TESTING=OFF \
    && python3 -m pytest /opt/slam_ws/src/sanehal_sim/test -q \
    && rm -rf build log
COPY docker/sim/entrypoint.sh /usr/local/bin/sanehal-sim-entrypoint
ENTRYPOINT ["/usr/local/bin/sanehal-sim-entrypoint"]
CMD ["ros2", "launch", "sanehal_sim", "sim.launch.py"]
