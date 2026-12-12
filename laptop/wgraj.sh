#!/bin/bash
cd "$(dirname "$0")/.." || exit 1
source laptop/ustawienia.env
KALIBRACJA=0
[ "$1" = "--kalibracja" ] && KALIBRACJA=1
set -e

echo "1/4 pliki na RP4"
ssh "$RP4" 'mkdir -p ~/kalib ~/mapy ~/logi ~/etapy/05a ~/etapy/06 ~/.wgrywanie'
scp rp4/*.py rp4/*.sh rp4/*.yaml rp4/*.html "$RP4":
scp archiwum/etap05a_okrazenia_slam/rp4/owal_jazda.py archiwum/etap05a_okrazenia_slam/rp4/slam_lokalizacja.yaml "$RP4":etapy/05a/
scp archiwum/etap06_przeszkody_lidar/rp4/owal_jazda.py archiwum/etap06_przeszkody_lidar/rp4/przeszkody.py "$RP4":etapy/06/
scp rp4/mapy/* "$RP4":mapy/
scp rp4/kalib/t265.yaml "$RP4":kalib/
if [ $KALIBRACJA = 1 ] || ! ssh "$RP4" 'test -f ~/kalib/owal.json'; then
  scp rp4/kalib/owal.json "$RP4":kalib/
else
  echo "zostaje kalibracja z RP4, nadpisanie: ./wgraj.sh --kalibracja"
fi
scp rp4/ros2_ws/src/jetracer_description/launch/jetracer_bringup.launch.py "$RP4":.wgrywanie/
scp -r rp4/uslugi "$RP4":.wgrywanie/

echo "2/4 uslugi na RP4 (haslo sudo)"
ssh -t "$RP4" 'set -e
chmod +x ~/*.sh
L=~/ros2_ws/src/jetracer_description/launch/jetracer_bringup.launch.py
[ -f $L.oryginal ] || cp $L $L.oryginal
cp ~/.wgrywanie/jetracer_bringup.launch.py $L
sudo cp -r ~/.wgrywanie/uslugi/. /etc/systemd/system/
sudo systemctl daemon-reload
sudo loginctl enable-linger $USER
sudo systemctl enable jetracer-bringup jetracer-odomtf jetracer-most
sudo systemctl restart jetracer-bringup jetracer-odomtf jetracer-most'

echo "3/4 pliki na Jetsona"
ssh "$JETSON" 'mkdir -p ~/.wgrywanie'
scp jetson/*.py jetson/*.sh "$JETSON":
scp jetson/uslugi/cmd-receiver.service "$JETSON":.wgrywanie/

echo "4/4 usluga na Jetsonie (haslo sudo)"
ssh -t "$JETSON" 'set -e
chmod +x ~/*.sh
sudo cp ~/.wgrywanie/cmd-receiver.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable cmd-receiver
sudo systemctl restart cmd-receiver'
echo "wgrane, sprawdz: ./polacz.sh"
