#!/bin/bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/jazzy/setup.bash
tmux kill-session -t loc 2>/dev/null
sleep 2
tmux new-session -d -s loc "bash -c \"export FASTDDS_BUILTIN_TRANSPORTS=UDPv4; source /opt/ros/jazzy/setup.bash; (ros2 run nav2_map_server map_server --ros-args --params-file ~/amcl_owal.yaml &); (ros2 run nav2_amcl amcl --ros-args --params-file ~/amcl_owal.yaml &); ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_loc --params-file ~/amcl_owal.yaml 2>&1 | tee /tmp/loc.log\""
sleep 18
if [ "$1" = "sprawdz" ]; then
  timeout 20 python3 -c "
import sys; sys.path.insert(0, '/home/rb_jetracer')
import kal_auto as K
r = K.read_pose(1.5)
print('AMCL: x=%.3f y=%.3f yaw=%.1f rozrzut %.1f cm' % (r[0], r[1], r[2], r[3] * 100) if r else 'AMCL: brak pozycji')
"
  exit 0
fi
timeout $((100 + ${1:-3} * 30)) python3 ~/owal_jazda.py --okrazenia "${1:-3}" 2>&1 | tee /tmp/jazda.out
