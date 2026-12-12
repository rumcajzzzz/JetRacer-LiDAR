#!/bin/bash
if [ "$1" = "stop" ]; then
  pkill -INT -f "^python3 .*owal_jazda.py" && echo "zatrzymuje" || echo "nic nie jedzie"
  exit 0
fi
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/jazzy/setup.bash
for proba in 1 2 3; do
  tmux kill-session -t loc 2>/dev/null
  pkill -f "^/opt/ros/jazzy/lib/nav2_[a-z_]+/[a-z_]+ --ros-args.*amcl_owal.yaml" 2>/dev/null
  rm -f /tmp/loc.log
  sleep 2
  tmux new-session -d -s loc "bash -c \"export FASTDDS_BUILTIN_TRANSPORTS=UDPv4; source /opt/ros/jazzy/setup.bash; (ros2 run nav2_map_server map_server --ros-args --params-file ~/amcl_owal.yaml &); (ros2 run nav2_amcl amcl --ros-args --params-file ~/amcl_owal.yaml &); ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_loc --params-file ~/amcl_owal.yaml 2>&1 | tee /tmp/loc.log\""
  for i in $(seq 1 25); do
    sleep 1
    grep -q "Managed nodes are active" /tmp/loc.log 2>/dev/null && break
  done
  if grep -q "Managed nodes are active" /tmp/loc.log 2>/dev/null; then
    break
  fi
  echo "AMCL nie wystartowal (proba $proba), ponawiam"
done
sleep 2
python3 ~/poza_startu.py
sleep 3
if [ "$1" = "sprawdz" ]; then
  timeout 20 python3 -c "
import sys; sys.path.insert(0, '/home/rb_jetracer')
import kal_auto as K
r = K.read_pose(1.5)
print('AMCL: x=%.3f y=%.3f yaw=%.1f rozrzut %.1f cm' % (r[0], r[1], r[2], r[3] * 100) if r else 'AMCL: brak pozycji')
"
  exit 0
fi
K=~/logi/konsola_$(date +%Y%m%d_%H%M%S).txt
pgrep -f "controller_server .*nav2_mppi.yaml" > /dev/null && N=mppi || N=rpp
echo "kontroler: $N" | tee /tmp/jazda.out "$K"
timeout --foreground $((100 + ${1:-3} * 30)) python3 ~/owal_jazda.py --okrazenia "${1:-3}" "${@:2}" 2>&1 | (trap "" INT HUP; exec tee -a /tmp/jazda.out "$K")
