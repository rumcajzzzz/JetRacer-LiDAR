#!/bin/bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/jazzy/setup.bash
SRODOWISKO="export FASTDDS_BUILTIN_TRANSPORTS=UDPv4; source /opt/ros/jazzy/setup.bash"
CFG=$HOME/ros2_ws/src/jetracer_description/config/slam_no_loop.yaml

slam() {
  tmux kill-session -t slam 2>/dev/null
  tmux kill-session -t loc 2>/dev/null
  pkill -f "nav2_[a-z_]+/[a-z_]+ --ros-args.*amcl_owal.yaml" 2>/dev/null
  sleep 2
  tmux new-session -d -s slam "bash -c \"$SRODOWISKO; ros2 launch slam_toolbox $1 slam_params_file:=$2 2>&1 | tee /tmp/slam.log\""
  sleep 20
  tmux has-session -t slam 2>/dev/null || { echo "SLAM nie wystartowal, log: /tmp/slam.log"; exit 1; }
}

kamera_na_rp4() {
  ~/t265_tryb.sh | grep -q "^tryb: rp4" && return
  echo "najpierw przeloz T265 do RP4 i wykonaj ./t265_tryb.sh rp4"; exit 1
}

case "$1" in
  mapa)
    slam online_async_launch.py "$CFG"
    echo "mapowanie trwa; prowadz auto przez teleop.py, potem ./tylko_rp4.sh zapisz NAZWA"
    ;;
  zapisz)
    [ -n "$2" ] || { echo "podaj nazwe mapy"; exit 1; }
    [ -e ~/mapy/"$2".yaml ] && { echo "mapa $2 juz istnieje"; exit 1; }
    mkdir -p ~/mapy
    timeout 30 ros2 run nav2_map_server map_saver_cli -f ~/mapy/"$2" --ros-args -p map_subscribe_transient_local:=true
    timeout 20 ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: $HOME/mapy/$2}"
    ls -la ~/mapy/"$2".*
    ;;
  slam)
    kamera_na_rp4
    M=$(awk '/map_file_name/ {print $2}' ~/etapy/05a/slam_lokalizacja.yaml)
    [ -f "$M.posegraph" ] || { echo "brak $M.posegraph; ten plik nie jest w repo, opis w Instrukcja.md"; exit 1; }
    echo rpp > ~/kontroler.txt
    ~/start.sh || exit 1
    slam localization_launch.py ~/etapy/05a/slam_lokalizacja.yaml
    echo "gotowe, silniki stoja; jazda: ./tylko_rp4.sh jedz slam 3"
    ;;
  amcl)
    kamera_na_rp4
    tmux kill-session -t slam 2>/dev/null
    echo rpp > ~/kontroler.txt
    ~/start.sh || exit 1
    echo "gotowe, silniki stoja; jazda: ./tylko_rp4.sh jedz amcl 3"
    ;;
  jedz)
    case "$2" in
      slam) K=05a ;;
      amcl) K=06 ;;
      *) echo "uzycie: ./tylko_rp4.sh jedz slam|amcl [okrazenia]"; exit 1 ;;
    esac
    kamera_na_rp4
    [ "$2" = amcl ] && ~/jazda.sh sprawdz
    N=${3:-3}
    exec timeout --foreground $((100 + N * 30)) python3 ~/etapy/$K/owal_jazda.py --okrazenia "$N"
    ;;
  stop)
    pkill -INT -f "^python3 .*owal_jazda.py" 2>/dev/null && sleep 3
    tmux kill-session -t slam 2>/dev/null
    echo "SLAM zatrzymany"
    ;;
  *) echo "uzycie: ./tylko_rp4.sh mapa | zapisz NAZWA | slam | amcl | jedz slam|amcl [okrazenia] | stop"; exit 1 ;;
esac
