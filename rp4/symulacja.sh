#!/bin/bash
export ROS_DOMAIN_ID=77 FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/jazzy/setup.bash
PLIK="$1"; shift
/opt/ros/jazzy/lib/nav2_controller/controller_server --ros-args --params-file "$PLIK" > /tmp/sym_nav.log 2>&1 &
A=$!
/opt/ros/jazzy/lib/nav2_lifecycle_manager/lifecycle_manager --ros-args -r __node:=lifecycle_manager_nav --params-file "$PLIK" > /tmp/sym_lc.log 2>&1 &
B=$!
trap 'kill $B $A 2>/dev/null; sleep 1; kill -9 $B $A 2>/dev/null' EXIT
sleep 1
T0=$(awk '{print $14+$15}' /proc/$A/stat); S0=$(date +%s%N)
timeout 200 python3 ~/symulacja.py "$@"
T1=$(awk '{print $14+$15}' /proc/$A/stat); S1=$(date +%s%N)
echo "kontroler: $(( (T1-T0)*1000000000/(S1-S0) ))% jednego rdzenia; przekroczenia czasu: $(grep -c 'missed its desired rate' /tmp/sym_nav.log)"
grep -iE "error|exception|fail" /tmp/sym_nav.log | cut -c1-200 | sort | uniq -c | head -5
