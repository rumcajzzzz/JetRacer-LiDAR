#!/bin/bash
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source /opt/ros/jazzy/setup.bash
SRODOWISKO="export FASTDDS_BUILTIN_TRANSPORTS=UDPv4; source /opt/ros/jazzy/setup.bash"
NAV2="^/opt/ros/jazzy/lib/nav2_[a-z0-9_]+/[a-z0-9_]+ --ros-args.*"

sesja() {
  rm -f "/tmp/$1.log"
  tmux new-session -d -s "$1" "bash -c \"$SRODOWISKO; $2 2>&1 | tee /tmp/$1.log\""
}

zamknij() {
  tmux kill-session -t "$1" 2>/dev/null
  [ -n "$2" ] && pkill -f "$2" 2>/dev/null
  sleep 1
}

temat() {
  timeout 8 ros2 topic echo --once --qos-reliability best_effort "$1" > /dev/null 2>&1
}

wynik() {
  if [ "$1" = 0 ]; then echo "  OK    $2"; else echo "  BLAD  $2"; fi
}

wybrany() {
  if [ "$(cat ~/kontroler.txt 2>/dev/null)" = mppi ]; then echo mppi; else echo rpp; fi
}

kontroler() {
  if [ "$(wybrany)" = mppi ]; then PLIK=nav2_mppi.yaml; else PLIK=nav2_owal.yaml; fi
  for proba in 1 2 3; do
    zamknij nav "${NAV2}nav2_(owal|mppi).yaml"
    sesja nav "(ros2 run nav2_controller controller_server --ros-args --params-file ~/$PLIK &); ros2 run nav2_lifecycle_manager lifecycle_manager --ros-args -r __node:=lifecycle_manager_nav --params-file ~/$PLIK"
    for i in $(seq 1 25); do
      sleep 1
      grep -q "Managed nodes are active" /tmp/nav.log 2>/dev/null && break 2
    done
    echo "kontroler nie wystartowal (proba $proba)"
  done
  grep -q "Managed nodes are active" /tmp/nav.log || return 1
}

zmien() {
  if pgrep -f "python3 .*owal_jazda.py" > /dev/null; then
    echo "trwa jazda, najpierw: ./jazda.sh stop"; exit 1
  fi
  echo "$1" > ~/kontroler.txt
  kontroler || exit 1
  echo "kontroler: $1"
}

stan() {
  echo "  kontroler: $(wybrany)"
  for u in jetracer-bringup jetracer-odomtf jetracer-most; do
    systemctl is-active --quiet $u; wynik $? "usluga $u"
  done
  ping -c1 -W1 10.0.0.2 > /dev/null 2>&1; wynik $? "kabel do Jetsona"
  for s in most nav loc cm podglad; do
    tmux has-session -t $s 2>/dev/null; wynik $? "sesja $s"
  done
  for t in /scan /camera/pose/sample /camera_scan; do
    temat $t; wynik $? "dane $t"
  done
}

stop() {
  pkill -INT -f "python3 .*owal_jazda.py" 2>/dev/null && sleep 3
  zamknij podglad
  zamknij cm "${NAV2}costmap_podglad.yaml"
  zamknij nav "${NAV2}nav2_(owal|mppi).yaml"
  zamknij loc "${NAV2}amcl_owal.yaml"
  zamknij most
  echo "zatrzymano; dzialaja tylko uslugi startujace z systemem"
}

start() {
  if pgrep -f "python3 .*owal_jazda.py" > /dev/null; then
    echo "trwa jazda, najpierw: ./start.sh stop"; exit 1
  fi
  echo "1/5 dane z kamery"
  zamknij most
  sesja most "python3 ~/t265_most.py"
  sleep 3
  if ! temat /camera/pose/sample; then
    echo "brak pozycji z kamery; uruchom na Jetsonie ./t265_start.sh i powtorz"; exit 1
  fi
  echo "2/5 kontroler"
  kontroler || exit 1
  echo "3/5 mapa i polozenie"
  ~/jazda.sh sprawdz
  echo "4/5 mapa kosztow do podgladu"
  zamknij cm "${NAV2}costmap_podglad.yaml"
  sesja cm "ros2 run nav2_costmap_2d nav2_costmap_2d --ros-args --params-file ~/costmap_podglad.yaml"
  sleep 6
  timeout 15 ros2 lifecycle set /costmap configure
  timeout 15 ros2 lifecycle set /costmap activate
  echo "5/5 podglad http://<adres Wi-Fi RP4>:8080 (adresy RP4: $(hostname -I))"
  zamknij podglad
  sesja podglad "python3 ~/podglad.py"
  sleep 4
  stan
  echo "silniki stoja; jazda: ./jazda.sh 3"
}

case "$1" in
  stop) stop ;;
  stan) stan ;;
  rpp|mppi) zmien "$1" ;;
  "") start ;;
  *) echo "uzycie: ./start.sh [stan|stop|rpp|mppi]" ;;
esac
