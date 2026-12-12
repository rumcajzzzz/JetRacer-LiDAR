#!/bin/bash
cd "$(dirname "$0")" || exit 1
source ./ustawienia.env

uzycie() {
  cat <<'T'
uzycie: ./jedz.sh <tryb> [okrazenia] [--bez-przeszkod]

  rpp [N]              jazda na RPP, kamera na Jetsonie
  mppi [N]             jazda na MPPI, kamera na Jetsonie
  rp4-amcl [N]         wszystko na RP4, AMCL i omijanie samym LiDAR-em (krok 6)
  rp4-slam [N]         wszystko na RP4, SLAM Toolbox bez omijania (krok 5a, jezdzil niedokladnie)
  teleop               sterowanie klawiszami
  symulacja [rpp|mppi] proba kontrolera bez silnikow
  kamera jetson|rp4    zmiana trybu po przelozeniu kabla T265
  stan                 co dziala
  stop                 zatrzymanie jazdy
  koniec               zatrzymanie jazdy i wszystkich programow
T
}

start() {
  echo "Auto na tasmie startowej, tor wolny, okno zasloniete. Silniki rusza."
  read -r -p "Wpisz start: " S
  [ "$S" = "start" ] || { echo "przerwane"; exit 1; }
}

tryb_kamery() {
  ssh "$RP4" '~/t265_tryb.sh' | grep -q "^tryb: $1" && return
  echo "kamera nie jest w trybie $1; przeloz kabel T265 i wykonaj ./jedz.sh kamera $1"
  exit 1
}

TRYB="$1"; shift
N=3
BEZ=0
for A in "$@"; do
  case "$A" in
    --bez-przeszkod) BEZ=1 ;;
    [0-9]|[0-9][0-9]) N="$A" ;;
    rpp|mppi|jetson|rp4) WYBOR="$A" ;;
    *) uzycie; exit 1 ;;
  esac
done

case "$TRYB" in
  rpp|mppi)
    tryb_kamery jetson
    ssh "$JETSON" ./t265_start.sh || exit 1
    ssh "$RP4" "echo $TRYB > ~/kontroler.txt && ./start.sh" || exit 1
    start
    if [ $BEZ = 1 ]; then ssh -t "$RP4" "./jazda.sh $N --przeszkody 0"; else ssh -t "$RP4" "./jazda.sh $N"; fi
    ;;
  rp4-amcl|rp4-slam)
    tryb_kamery rp4
    ssh "$RP4" "./tylko_rp4.sh ${TRYB#rp4-}" || exit 1
    start
    ssh -t "$RP4" "./tylko_rp4.sh jedz ${TRYB#rp4-} $N"
    ;;
  teleop)
    start
    ssh -t "$RP4" "export FASTDDS_BUILTIN_TRANSPORTS=UDPv4; source /opt/ros/jazzy/setup.bash; python3 ~/teleop.py"
    ;;
  symulacja)
    if [ "${WYBOR:-mppi}" = rpp ]; then P=nav2_owal.yaml; else P=nav2_mppi.yaml; fi
    ssh "$RP4" "./symulacja.sh ~/$P --olek 1 --butelki $((1 - BEZ))"
    ;;
  kamera)
    case "$WYBOR" in
      jetson) ssh -t "$RP4" "./t265_tryb.sh jetson 1.0" ;;
      rp4) ssh "$JETSON" "./t265_start.sh stop"; ssh -t "$RP4" "./t265_tryb.sh rp4" ;;
      *) uzycie; exit 1 ;;
    esac
    ;;
  stan) ssh "$RP4" "./t265_tryb.sh; ./start.sh stan" ;;
  stop) ssh "$RP4" "./jazda.sh stop" ;;
  koniec)
    ssh "$RP4" "./jazda.sh stop; sleep 3; ./tylko_rp4.sh stop; ./start.sh stop"
    ssh "$JETSON" "./t265_start.sh stop"
    ;;
  *) uzycie; exit 1 ;;
esac
