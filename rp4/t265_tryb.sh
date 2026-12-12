#!/bin/bash
D=/etc/systemd/system/jetracer-bringup.service.d
F=$D/t265-jetson.conf
DO=/etc/systemd/system/jetracer-odomtf.service.d
FO=$DO/t265-jetson.conf
SKALA=${2:-1.0}
case "$1" in
  jetson)
    sudo mkdir -p $D
    printf '%s\n' '[Service]' 'ExecStart=' "ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash; source /home/rb_jetracer/t265_ws/install/setup.bash; source /home/rb_jetracer/ros2_ws/install/setup.bash; exec ros2 launch jetracer_description jetracer_bringup.launch.py t265:=false'" > /tmp/t265-jetson.conf
    sudo cp /tmp/t265-jetson.conf $F
    sudo mkdir -p $DO
    printf '%s\n' '[Service]' 'ExecStart=' "ExecStart=/bin/bash -c 'source /opt/ros/jazzy/setup.bash; exec python3 /home/rb_jetracer/pose_to_tf.py --ros-args -p skala:=$SKALA'" > /tmp/t265-odomtf.conf
    sudo cp /tmp/t265-odomtf.conf $FO
    sudo systemctl daemon-reload
    sudo systemctl restart jetracer-bringup jetracer-odomtf
    tmux kill-session -t most 2>/dev/null
    tmux new-session -d -s most "export FASTDDS_BUILTIN_TRANSPORTS=UDPv4; source /opt/ros/jazzy/setup.bash; python3 ~/t265_most.py 2>&1 | tee /tmp/most.log"
    echo "tryb jetson: bringup bez T265, skala T265 $SKALA, most w tmux most"
    ;;
  rp4)
    tmux kill-session -t most 2>/dev/null
    sudo rm -f $F $FO
    sudo systemctl daemon-reload
    sudo systemctl restart jetracer-bringup jetracer-odomtf
    echo "tryb rp4: bringup z T265, most zatrzymany"
    ;;
  *)
    if [ -f $F ]; then echo "tryb: jetson, $(grep -o 'skala:=[0-9.]*' $FO)"; else echo "tryb: rp4"; fi
    tmux has-session -t most 2>/dev/null && tail -n 2 /tmp/most.log
    ;;
esac
