# VDBblox (IROS 2023): TSDF + ESDF mapping on OpenVDB, ROS 1 Noetic, CPU only.
#
# Build (from the repo root):
#   docker build --progress=plain -t vdbblox:demo .
# Demo (headless; downloads the first 1.5 GB of the Cow-and-Lady bag into /data when missing):
#   docker run --rm -v <data>:/data -v <out>:/out vdbblox:demo
# <data> must hold cow_and_lady_gt.ply (see docker/run_demo.sh); both folders must be writable by uid 1000.
# See docker/REPLICATION_LOG.md for the other runs. gcc 11, CMake 3.30, oneTBB 2021.10 and OpenVDB 10 follow the README.
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# snapshots.ros.org answers 403: use packages.ros.org with the current ROS signing key.
RUN for f in $(grep -rl 'snapshots.ros.org' /etc/apt/sources.list.d/ || true); do rm -f "$f"; done \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates software-properties-common \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros-latest.list \
    && add-apt-repository -y ppa:ubuntu-toolchain-r/test \
    && apt-get update && apt-get install -y --no-install-recommends \
       build-essential gcc-11 g++-11 git unzip python3-pip python3-catkin-tools python3-numpy python3-scipy \
       libeigen3-dev libpcl-dev libblosc-dev libgoogle-glog-dev libgflags-dev zlib1g-dev \
       libboost-iostreams-dev libboost-system-dev \
       ros-noetic-pcl-conversions ros-noetic-tf ros-noetic-tf-conversions ros-noetic-tf2-ros \
       ros-noetic-tf2-sensor-msgs ros-noetic-nav-msgs ros-noetic-visualization-msgs \
       ros-noetic-rosbag ros-noetic-rostopic ros-noetic-roslaunch \
    && rm -rf /var/lib/apt/lists/*
RUN pip3 install --no-cache-dir "cmake==3.30.1"
ENV CC=gcc-11 CXX=g++-11
ARG JOBS=2

RUN git clone -q --depth 1 -b v2021.10.0 https://github.com/oneapi-src/oneTBB.git /tmp/tbb \
    && cmake -S /tmp/tbb -B /tmp/tbb/build -DCMAKE_BUILD_TYPE=Release -DTBB_TEST=OFF \
    && cmake --build /tmp/tbb/build -j"$JOBS" && cmake --install /tmp/tbb/build && rm -rf /tmp/tbb
# OpenVDB asks for Boost 1.73; focal has 1.71, which PCL and ROS are linked to, and the core builds with it.
RUN git clone -q --depth 1 -b v10.0.1 https://github.com/AcademySoftwareFoundation/openvdb.git /tmp/openvdb \
    && grep -rlE 'BOOST_VERSION 1.73' /tmp/openvdb --include=CMakeLists.txt --include='*.cmake' \
       | xargs sed -i 's/BOOST_VERSION 1.73/BOOST_VERSION 1.71/' \
    && cmake -S /tmp/openvdb -B /tmp/openvdb/build -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=17 \
       -DOPENVDB_BUILD_BINARIES=OFF -DOPENVDB_CORE_STATIC=OFF \
    && cmake --build /tmp/openvdb/build -j"$JOBS" && cmake --install /tmp/openvdb/build \
    && rm -rf /tmp/openvdb && ldconfig

# Header-only libraries, at the versions of vdbblox_ros/3rdparty/*.cmake (libmorton is not listed there).
RUN mkdir -p /opt/thirdparty && cd /opt/thirdparty \
    && git clone -q --depth 1 -b v2.3.0 https://github.com/libigl/libigl.git \
    && git clone -q --depth 1 -b 1.22.10 https://github.com/strasdat/Sophus.git sophus \
    && git clone -q --depth 1 -b v0.2.12 https://github.com/Forceflow/libmorton.git

COPY vdbblox_ros /catkin_ws/src/vdbblox_ros
COPY docker /catkin_ws/docker
RUN cp /catkin_ws/docker/vdbblox_ros.cmake /catkin_ws/src/vdbblox_ros/CMakeLists.txt \
    && mkdir -p /opt/patched && cp -r /catkin_ws/src/vdbblox_ros /opt/patched/ && cd /opt/patched \
    && patch -p1 < /catkin_ws/docker/patches/fixes.patch \
    && source /opt/ros/noetic/setup.bash && cd /catkin_ws && catkin init \
    && catkin config --extend /opt/ros/noetic -DCMAKE_BUILD_TYPE=Release -DTHIRDPARTY_DIR=/opt/thirdparty \
       -DEVAL_SRC=/catkin_ws/docker/vdbblox_eval.cpp -DPATCHED_DIR=/opt/patched/vdbblox_ros \
    && catkin build --no-status -j"$JOBS" -p1 vdbblox_ros --make-args -j"$JOBS" \
    && chmod +x /catkin_ws/docker/*.sh \
    && useradd -m -u 1000 demo && mkdir -p /data /out && chown demo:demo /data /out

USER demo
ENTRYPOINT ["/catkin_ws/docker/entrypoint.sh"]
CMD ["/catkin_ws/docker/run_demo.sh"]
