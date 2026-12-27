# The fleet gateway on an operator laptop with no ROS 2 of its own (Ubuntu
# releases past 24.04 have no Jazzy debs): the gateway's fleet_tasks.py and a
# view-only operator console (rosbridge + webui/serve.py). The repo is
# mounted, not copied. Built and run by scripts/gateway.sh.
#
# Not the Jetson image (docker/jetson): that one is arm64 and carries Nav2,
# RTAB-Map and the camera driver, none of which a gateway runs. The relay
# (nodes/fleet_udp.py) stays in its own plain ros:jazzy-ros-base container
# (scripts/fleet_bridge.sh) so it can be restarted without the console.
FROM ros:jazzy-ros-base

ARG DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-rosbridge-suite \
      python3-numpy \
      python3-yaml \
    && rm -rf /var/lib/apt/lists/*
