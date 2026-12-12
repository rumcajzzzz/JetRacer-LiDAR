#!/bin/bash
# Uruchamiane na RP4 z ~/ros2_ws: buduje workspace, kopiuje programy do ~ i wlacza uslugi.
# ./instaluj.sh [--kalibracja]   --kalibracja nadpisuje owal zapisany na karcie
set -e
cd "$(dirname "$0")"
[ -f /opt/ros/jazzy/setup.bash ] || { echo "brak ROS 2 Jazzy, to nie ta karta"; exit 1; }
[ "$(id -un)" = rb_jetracer ] || { echo "uruchom jako rb_jetracer, uslugi maja te sciezki"; exit 1; }
[ "$(pwd -P)" = "$(cd "$HOME" && pwd -P)/ros2_ws" ] || { echo "repo musi lezec w ~/ros2_ws"; exit 1; }
[ -f "$HOME/t265_ws/install/setup.bash" ] || { echo "brak ~/t265_ws (sterownik T265), bez niego bringup nie wstanie"; exit 1; }

echo "1/3 budowanie workspace"
git submodule update --init
source /opt/ros/jazzy/setup.bash
colcon build

echo "2/3 programy do katalogu domowego"
mkdir -p ~/kalib ~/mapy ~/logi ~/etapy
cp jazda/*/*.py jazda/*/*.sh jazda/*/*.yaml jazda/*/*.html ~/
cp -r jazda/trasa/archiwum/. ~/etapy/
cp jazda/ustawienia/mapy/* ~/mapy/
cp jazda/kalibracja/kalib/t265.yaml ~/kalib/
if [ "$1" = "--kalibracja" ] || [ ! -f ~/kalib/owal.json ]; then
  cp jazda/kalibracja/kalib/owal.json ~/kalib/
else
  echo "zostaje owal z karty, nadpisanie: ./instaluj.sh --kalibracja"
fi
chmod +x ~/*.sh

echo "3/3 uslugi (haslo sudo)"
sudo cp -r jazda/komunikacja/uslugi/. /etc/systemd/system/
sudo systemctl daemon-reload
sudo loginctl enable-linger "$(id -un)"
sudo systemctl enable jetracer-bringup jetracer-odomtf jetracer-most
sudo systemctl restart jetracer-bringup jetracer-odomtf jetracer-most
# adres na kablu do Jetsona; osobny plik, konfiguracja Wi-Fi zostaje bez zmian
if ip -4 addr show eth0 2>/dev/null | grep -q "10\.0\.0\.1/"; then
  echo "kabel: 10.0.0.1 juz ustawione"
else
  read -r -p "Ustawic 10.0.0.1/24 na eth0? [t/N] " O || O=n
  if [ "$O" = t ]; then
    printf '%s\n' 'network:' '  version: 2' '  ethernets:' '    eth0:' '      optional: true' '      addresses: [10.0.0.1/24]' | sudo tee /etc/netplan/60-jetracer-eth0.yaml > /dev/null
    sudo chmod 600 /etc/netplan/60-jetracer-eth0.yaml
    if sudo netplan generate; then
      sudo netplan apply
    else
      sudo rm /etc/netplan/60-jetracer-eth0.yaml
      echo "netplan odrzucil konfiguracje, ustaw adres recznie (Instrukcja.md)"
    fi
  fi
fi
echo "gotowe; na Jetsonie: ./t265_start.sh, tutaj: ~/start.sh, potem ~/jazda.sh 3"
