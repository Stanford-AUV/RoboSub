# Simulation image on ROS 2 Humble, to match the sub.
#
# The sub runs Humble (RoboStack conda env, Python 3.10). The old .devcontainer runs the
# sim's ROS side on Jazzy, so in sim the stack ran on a different ROS version than on the
# vehicle. This image puts the sim's ROS side on Humble (Ubuntu 22.04, Python 3.10) with
# Gazebo Harmonic and Gazebo's Humble+Harmonic bridge (ros-humble-ros-gzharmonic).
#
# Build, from the repo root (also on Apple-silicon Macs):
#   docker build --platform linux/amd64 -t robosub-sim-humble -f docker/sim-humble.Dockerfile .
# Why amd64: Gazebo has published ros-humble-ros-gzharmonic for amd64 only. On an
# Apple-silicon Mac, Docker Desktop emulates amd64 (slower, fine for the ROS side).
#
# Run (mounts the repo at /ws; 4222 is the NATS port bridge_local.py on the Mac uses):
#   docker run -it --rm --platform linux/amd64 --name sim-humble -p 4222:4222 \
#     -v "$PWD":/ws robosub-sim-humble bash
#
# Only src/, requirements.txt and docker/sim-constraints.txt are sent to the build
# (see sim-humble.Dockerfile.dockerignore).

# Stage "pkgxml": keep only the package.xml files from src/, in their folders.
# rosdep (step 3 below) reads nothing else, so an ordinary code change no longer
# reruns step 3; only a package.xml edit (a dependency change) does.
FROM ros:humble AS pkgxml
COPY src /src
RUN mkdir /out && cd / && find src -name package.xml -exec cp --parents {} /out \;

FROM ros:humble

ENV DEBIAN_FRONTEND=noninteractive

# 1. Gazebo's own package server: Gazebo Harmonic, its Python bindings (used by
#    bridge_docker.py), and ros_gz compiled for Humble + Harmonic.
#    ros-humble-ros-gzharmonic conflicts with Humble's default ros-humble-ros-gz*
#    (built for Gazebo Fortress); the base image has neither, so nothing to remove.
RUN apt-get update && apt-get install -y --no-install-recommends curl lsb-release gnupg \
 && curl -fsSL https://packages.osrfoundation.org/gazebo.gpg \
      -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg \
 && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
      > /etc/apt/sources.list.d/gazebo-stable.list \
 && apt-get update && apt-get install -y --no-install-recommends \
      gz-harmonic \
      ros-humble-ros-gzharmonic \
      python3-gz-transport13 \
      python3-gz-msgs10 \
      python3-pip \
 && rm -rf /var/lib/apt/lists/*

# 2. NATS server: carries raw Gazebo messages between bridge_local.py (Mac) and
#    bridge_docker.py (this container). Only needed when Gazebo runs on the Mac.
#    Ubuntu 22.04 has no nats-server package (24.04 does, which is why the old Jazzy
#    container could apt-install it), so download the official release instead.
ARG NATS_VERSION=2.10.24
RUN curl -fsSL "https://github.com/nats-io/nats-server/releases/download/v${NATS_VERSION}/nats-server-v${NATS_VERSION}-linux-$(dpkg --print-architecture).tar.gz" \
      | tar -xz -C /tmp \
 && mv /tmp/nats-server-v${NATS_VERSION}-linux-*/nats-server /usr/local/bin/nats-server \
 && rm -rf /tmp/nats-server-v${NATS_VERSION}-linux-* \
 && nats-server --version

# 3. The repo's dependencies, baked in so every container starts ready.
#    rosdep reads every package.xml under src/. The gz-* keys are skipped because
#    step 1 already installed Harmonic, and rosdep would otherwise try Fortress packages.
#    -r keeps going past keys it cannot resolve; read its warnings.
#    NumPy stays below 2 (and below 1.25, the newest Ubuntu 22.04's SciPy 1.8 accepts):
#    Humble's apt packages (SciPy, cv_bridge) are compiled against NumPy 1.x and crash on
#    NumPy 2 ("numpy.dtype size changed"). The newest opencv-python requires NumPy >= 2,
#    so it is held at 4.11, the last release that allows NumPy 1.x.
#    setuptools is then put back to 58.2.0, the version commonly used with Humble's colcon:
#    a newer one gets pulled in by the requirements, needs a newer `packaging` than Ubuntu's,
#    and makes every Python package build fail ("unexpected keyword argument
#    'strip_trailing_zero'").
COPY --from=pkgxml /out/src /tmp/deps/src
COPY requirements.txt /tmp/deps/requirements.txt
# Exact versions for everything pip installs below, so a rebuild gets the same packages
# every time instead of whatever is newest that day (see the file's header).
COPY docker/sim-constraints.txt /tmp/deps/sim-constraints.txt
RUN apt-get update && rosdep update --rosdistro humble \
 && rosdep install -r --from-paths /tmp/deps/src --ignore-src -y --rosdistro humble \
      --skip-keys "gz-msgs10 gz-transport13 gz-common5 gz-gui8 gz-plugin2 gz-rendering8 gz-math8 gz-tools2 gz-cmake3 ros_gz ros_gz_bridge ros_gz_sim ros_gz_interfaces" \
 && python3 -m pip install --no-cache-dir -r /tmp/deps/requirements.txt -c /tmp/deps/sim-constraints.txt "numpy<1.25" "opencv-python<4.12" \
 && python3 -m pip install --no-cache-dir "setuptools==58.2.0" \
 && rm -rf /var/lib/apt/lists/* /tmp/deps

# 4. Two Gazebo plugins, rebuilt with fixes that are merged upstream but not in a release yet:
#    - Buoyancy: gz-math 7.6 and 7.7 put the centre of buoyancy of a nearly level box that is
#      partly out of the water up to kilometres away, which throws the vehicle into a spin (or
#      crashes Gazebo) at the surface. https://github.com/gazebosim/gz-math/pull/852
#    - Hydrodynamics: gz-sim 8.16.0 applies the added-mass Coriolis force with the wrong sign, so
#      turning while moving gains energy. https://github.com/gazebosim/gz-sim/pull/4375
#    Remove this step when libgz-math7 is newer than 7.7.0 and libgz-sim8 is newer than 8.16.0.
ARG GZ_MATH_FIX=4ab46faa25015734a3bd52854ec06e0bf11b1bd4
ARG GZ_SIM_FIX=91c6c2e3503a3488cf97f35870b0e9f10c4b021f
RUN mkdir /tmp/gz && cd /tmp/gz && GZ=https://raw.githubusercontent.com/gazebosim \
 && curl -fsSL -o /usr/include/gz/math7/gz/math/detail/Box.hh $GZ/gz-math/$GZ_MATH_FIX/include/gz/math/detail/Box.hh \
 && for f in buoyancy/Buoyancy.cc buoyancy/Buoyancy.hh hydrodynamics/Hydrodynamics.cc \
             hydrodynamics/Hydrodynamics.hh hydrodynamics/HydrodynamicsUtils.hh; do \
      curl -fsSL -O $GZ/gz-sim/$GZ_SIM_FIX/src/systems/$f || exit 1; done \
 && for name in Buoyancy Hydrodynamics; do \
      g++ -std=c++17 -O2 -fPIC -shared $name.cc $(pkg-config --cflags --libs gz-sim8 gz-common5-graphics eigen3) \
        -o "$(readlink -f /usr/lib/*-linux-gnu/gz-sim-8/plugins/libgz-sim8-$(echo $name | tr A-Z a-z)-system.so)" || exit 1; done \
 && rm -rf /tmp/gz

# 5. Environment. GZ_VERSION tells ros_gz-based builds which Gazebo to use.
#    GZ_PARTITION keeps this container's Gazebo traffic separate (same value the
#    old devcontainer used).
ENV GZ_VERSION=harmonic
ENV GZ_PARTITION=127.0.0.1:ros
ENV GZ_SIM_RESOURCE_PATH=/ws/src/simulation/simulation/models
ENV PYTHONPATH=/ws/src/simulation
WORKDIR /ws
RUN echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc \
 && echo "[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash" >> /root/.bashrc
