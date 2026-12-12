#!/bin/bash
# Uruchamiane na Jetsonie: kopiuje programy do ~ i wlacza odbiornik komend.
set -e
cd "$(dirname "$0")"
python3 -c "import jetracer" 2>/dev/null || { echo "brak pakietu jetracer, to nie ta karta"; exit 1; }
cp cmd_receiver.py t265_jetson.py t265_start.sh ~/
chmod +x ~/t265_start.sh
# modul kamery Norberta; kopii, ktora juz jest na karcie, nie nadpisujemy
mkdir -p ~/jetracer/notebooks/t265_scan
[ -f ~/jetracer/notebooks/t265_scan/t265_scan.py ] || cp t265_scan/t265_scan.py ~/jetracer/notebooks/t265_scan/
sudo cp uslugi/cmd-receiver.service /etc/systemd/system/
sudo systemctl daemon-reload
sudo systemctl enable cmd-receiver
sudo systemctl restart cmd-receiver
# adres na kablu do RP4
if ip -4 addr show eth0 2>/dev/null | grep -q "10\.0\.0\.2/"; then
  echo "kabel: 10.0.0.2 juz ustawione"
else
  read -r -p "Ustawic 10.0.0.2/24 na eth0 (bez bramy)? [t/N] " O || O=n
  if [ "$O" = t ]; then
    C=$(nmcli -t -f NAME,DEVICE con show | awk -F: '$2=="eth0"{print $1; exit}')
    if [ -z "$C" ]; then
      C=jetracer-eth0
      nmcli -t -f NAME con show | grep -qx "$C" || sudo nmcli con add type ethernet ifname eth0 con-name "$C"
    fi
    sudo nmcli con mod "$C" ipv4.method manual ipv4.addresses 10.0.0.2/24 ipv4.gateway "" ipv4.never-default yes
    sudo nmcli con up "$C" || echo "polaczenie nie wstalo, sprawdz kabel i powtorz: sudo nmcli con up \"$C\""
  fi
fi
echo "gotowe; kamera: ~/t265_start.sh"
