#!/bin/bash
cd "$(dirname "$0")" || exit 1
source ./ustawienia.env
BLEDY=0

wynik() {
  if [ "$1" = 0 ]; then echo "  OK    $2"; else echo "  BLAD  $2"; BLEDY=1; fi
}

zdalnie() {
  ssh -n -o BatchMode=yes -o ConnectTimeout=6 "$1" "$2" > /dev/null 2>&1
}

if [ "$1" = "klucz" ]; then
  [ -f ~/.ssh/id_ed25519.pub ] || ssh-keygen -t ed25519 -N "" -f ~/.ssh/id_ed25519 || exit 1
  for H in "$RP4" "$JETSON"; do
    echo "klucz dla $H, podaj haslo konta"
    ssh-copy-id -i ~/.ssh/id_ed25519.pub "$H" || exit 1
  done
fi

zdalnie "$RP4" true; wynik $? "SSH do RP4 ($RP4)"
zdalnie "$JETSON" true; wynik $? "SSH do Jetsona ($JETSON)"
zdalnie "$RP4" "ping -c1 -W1 10.0.0.2"; wynik $? "kabel RP4 -> Jetson (10.0.0.2)"
for U in jetracer-bringup jetracer-odomtf jetracer-most; do
  zdalnie "$RP4" "systemctl is-active $U"; wynik $? "usluga $U na RP4"
done
zdalnie "$JETSON" "systemctl is-active cmd-receiver"; wynik $? "usluga cmd-receiver na Jetsonie"
[ $BLEDY = 0 ] || echo "adresy sa w laptop/ustawienia.env, pomoc w Instrukcja.md"
exit $BLEDY
