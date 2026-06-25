#!/bin/bash

set -e

xhost +local:docker > /dev/null

docker run --rm -it \
  --name target_generation \
  --network host \
  --ipc host \
  -e DISPLAY=$DISPLAY \
  -e QT_X11_NO_MITSHM=1 \
  -e ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0} \
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
  -v "$(pwd)":/workspace/target-generation \
  target-generation:humble
