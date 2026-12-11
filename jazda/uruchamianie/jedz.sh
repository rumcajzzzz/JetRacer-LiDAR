#!/bin/bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/jazzy/setup.bash
exec python3 /home/rb_jetracer/teleop.py
