# Instrukcja uruchomienia

RP4 liczy położenie i trasę, Jetson steruje silnikiem i serwem. Najpierw łączymy się z oboma, potem potrzebna jest mapa pokoju, na mapie owal, a dopiero wtedy wybieramy, czym jechać. Każdy krok zależy od poprzedniego.

W tym samym pokoju i z torem w tym samym miejscu mapa i owal są już w repo, więc po kroku 1 można przejść od razu do jazdy.

## Drzewko

```
1. Połączenie po SSH i instalacja
   |
2. Mapa pokoju ------------------ 5. Planowanie w RViz (bez jazdy)
   |
3. Owal na mapie
   |
4. Jazda
   |-- 4A. MPPI            kamera na Jetsonie    ./jedz.sh mppi 3
   |-- 4B. RPP             kamera na Jetsonie    ./jedz.sh rpp 3
   |-- 4C. AMCL            wszystko na RP4       ./jedz.sh rp4-amcl 3
   `-- 4D. SLAM Toolbox    wszystko na RP4       ./jedz.sh rp4-slam 3
```

## Przed każdą jazdą

- auto dokładnie na taśmie startowej (program tego nie sprawdzi)
- okno zasłonięte, słońce oślepia T265
- ludzie co najmniej 0,7 m od auta
- bateria silników powyżej 11 V
- Ctrl+C zatrzymuje auto, z drugiego terminala `./jedz.sh stop`

Skrypty z `laptop/` i `jazda/uruchamianie/tylko_rp4.sh` powstały po ostatniej jeździe i były sprawdzone tylko na atrapach. Przy pierwszym użyciu trzymaj koła w powietrzu.

---

## 1. Połączenie po SSH

Potrzebne: laptop z Bashem (Ubuntu albo Git Bash), karta RP4 z obrazem od Olka (`~/ros2_ws`, `~/t265_ws`), Jetson z JetPack i pakietem `jetracer`. Laptop, RP4 i Jetson w tej samej sieci Wi-Fi.

1. Kabel Ethernet (`instaluj.sh` pyta o ustawienie adresu, niżej wersja ręczna): RP4 `10.0.0.1/24`, Jetson `10.0.0.2/24`, bez bramy.

   RP4, w `/etc/netplan/50-cloud-init.yaml` pod `network: ethernets:`, potem `sudo netplan apply`:
   ```yaml
   eth0:
     optional: true
     dhcp4: true
     addresses: [10.0.0.1/24]
   ```
   Jetson:
   ```bash
   sudo nmcli con mod "Wired connection 1" ipv4.method manual ipv4.addresses 10.0.0.2/24 ipv4.gateway "" ipv4.never-default yes
   sudo nmcli con up "Wired connection 1"
   ```
2. Wpisz adresy Wi-Fi do `laptop/ustawienia.env`.
3. Zainstaluj programy na obu urządzeniach, jak w [README.md](README.md) (`instaluj.sh`). Zamiast tego można wgrać je z laptopa:
   ```bash
   cd laptop
   ./polacz.sh klucz   # klucz SSH i test połączenia
   ./wgraj.sh          # kopiuje pliki, zapyta o hasło sudo
   ./polacz.sh         # wszystko powinno być OK
   ```

Ręcznie: `ssh rb_jetracer@<adres RP4>` i `ssh jetson@<adres Jetsona>`. Bez Wi-Fi: RP4 przez USB-UART, Jetson przez USB (115200).

## Nowa sieć Wi-Fi

Laptop, RP4 i Jetson muszą być w tej samej sieci. Sama jazda idzie po kablu, Wi-Fi służy do SSH i podglądu. Bez sieci wejdź na RP4 przez USB-UART, na Jetsona przez USB (115200).

RP4:

```bash
sudo tee /etc/netplan/60-wifi.yaml > /dev/null <<'KONIEC'
network:
  version: 2
  wifis:
    wlan0:
      dhcp4: true
      access-points:
        "NAZWA_SIECI":
          password: "HASLO_DO_SIECI"
KONIEC
sudo chmod 600 /etc/netplan/60-wifi.yaml
sudo netplan apply
ip -4 addr show wlan0     # adres RP4
```

Jetson:

```bash
sudo nmcli dev wifi connect "NAZWA_SIECI" password "HASLO_DO_SIECI"
ip -4 addr show wlan0     # adres Jetsona
```

Nowe adresy wpisz do `laptop/ustawienia.env`. Adres nadaje router, więc może się zmienić. Hasła do sieci nie wrzucaj do repo.

## 2. Mapa pokoju

Gotowa mapa: `jazda/ustawienia/mapy/pokoj_2026-12-11`. Nową robi się tylko po zmianie pokoju albo ustawienia mebli.

Który kod: `tylko_rp4.sh` (SLAM Toolbox z `slam_no_loop.yaml`), `teleop.py`.

1. Auto na taśmie startowej. Najprościej z kamerą w RP4: przełóż kabel (niebieski port USB), potem na laptopie `./jedz.sh kamera rp4`.
2. Na RP4:
   ```bash
   ./start.sh stop
   ./tylko_rp4.sh mapa
   ```
3. Na laptopie przejedź powoli pokój: `./jedz.sh teleop`
4. Wróć autem na taśmę, ustaw równo i jeszcze przy działającym SLAM wyznacz owal (krok 3). Potem:
   ```bash
   ./tylko_rp4.sh zapisz nowa_mapa
   ./tylko_rp4.sh stop
   ```
5. Wpisz nową mapę w `amcl_owal.yaml` (`yaml_filename`) i `owal_jazda.py` (`--mapa`), a w `costmap_podglad.yaml` jej początek (`origin_x`, `origin_y`).
6. Kamera z powrotem na Jetsona: przełóż kabel, `./jedz.sh kamera jetson`.

## 3. Owal na mapie

Owal to trasa, po której auto jedzie. Leży w `~/kalib/owal.json` razem z miejscem startu. Dla naszego pokoju jest gotowy.

Po zmianie mapy (tego jeszcze nie sprawdzaliśmy): tor leży zawsze tak samo względem taśmy, więc owal liczy się od miejsca startu.

1. Auto równo na taśmie, SLAM z kroku 2 wciąż działa (`./start.sh` tu nie użyjemy, ustawiłby auto według starej mapy).
2. Na RP4: `python3 ~/owal_od_startu.py zapisz`
3. Jeśli auto zjeżdża coraz bardziej na końcu toru, popraw kąt, np. `python3 ~/owal_od_startu.py 1.5 zapisz`

Z butelek (`kalibracja.py`, tak powstał pierwszy owal): `baza` na pustym torze, ustaw 8 butelek, `wszystkie`, `dopasuj`. Uwaga: `dopasuj` zapisuje owal bez miejsca startu (`start_olka`), więc przed tym zrób kopię `owal.json` i przepisz z niej to pole.

## 4. Jazda

Wszystkie polecenia z folderu `laptop/`. Skrypt sam uruchomi programy i ruszy dopiero po wpisaniu `start`. Liczba to okrążenia.

### 4A. MPPI

```bash
./jedz.sh mppi 3
```
Który kod: Jetson `t265_jetson.py`, `cmd_receiver.py`; RP4 `start.sh`, `jazda.sh`, `owal_jazda.py`, `przeszkody.py`, `nav2_mppi.yaml`.
1. T265 wpięta w Jetsona, auto na taśmie.
2. Polecenie wyżej, potem `start`.

To wersja z ostatniego przejazdu: 10 okrążeń.

### 4B. RPP

```bash
./jedz.sh rpp 3
```
Który kod: jak 4A, tylko `nav2_owal.yaml`.
1. T265 w Jetsonie, auto na taśmie.
2. Polecenie wyżej, potem `start`.

Na pustym torze trzymał linię trochę równiej niż MPPI (2,0 cm wobec 2,4 cm).

Sam owal bez omijania (4A i 4B): `./jedz.sh mppi 3 --bez-przeszkod`

### 4C. AMCL, wszystko na RP4

```bash
./jedz.sh kamera rp4    # po przełożeniu kabla
./jedz.sh rp4-amcl 3
```
Który kod: `tylko_rp4.sh`, `~/etapy/06/` (wersja z etapu 6).
Po jeździe wróć z kamerą: kabel do Jetsona i `./jedz.sh kamera jetson`. Omija przeszkody samym LiDAR-em, więc nie widzi niższych niż ok. 11 cm. Jetson tylko steruje.

### 4D. SLAM Toolbox, wszystko na RP4

```bash
./jedz.sh kamera rp4
./jedz.sh rp4-slam 3
```
Który kod: `tylko_rp4.sh`, `~/etapy/05a/` (`owal_jazda.py`, `slam_lokalizacja.yaml`).
Bez omijania. Wyjeżdżał poza linię na łukach. Potrzebuje plików `pokoj_2026-12-11.posegraph` i `.data` w `~/mapy` (15 MB, nie ma ich w repo, powstają przy `zapisz`).

### Inne

| Polecenie | Co robi |
|---|---|
| `./jedz.sh symulacja mppi` | próba kontrolera bez silników |
| `./jedz.sh teleop` | jazda klawiszami |
| `./jedz.sh stan` | co działa |
| `./jedz.sh stop` | zatrzymuje jazdę |
| `./jedz.sh koniec` | zatrzymuje wszystko |

Mapa na żywo: `http://<adres RP4>:8080`

## 5. Planowanie w RViz, bez jazdy

Część przygotowana przez Olka: trasa z planera Nav2, mapa kosztów z tunelem i wygładzanie. Nic nie rusza silnikami. Wcześniej `./start.sh stop`, na RP4 `source ~/ros2_ws/install/setup.bash` i `P=~/ros2_ws/src/jetracer_description`. Każdy węzeł w osobnym terminalu, w RViz `Fixed Frame: map`.

Ścieżka do punktu (Smac Hybrid-A*, zamiast `X Y` i `START_X START_Y` wpisz współrzędne wolnych miejsc):

```bash
ros2 run nav2_map_server map_server --ros-args -p yaml_filename:="$P/maps/map03_1.yaml"
ros2 lifecycle set /map_server configure && ros2 lifecycle set /map_server activate
ros2 run tf2_ros static_transform_publisher --x START_X --y START_Y --frame-id map --child-frame-id base_link
ros2 run nav2_planner planner_server --ros-args --params-file "$P/config/nav2_params.yaml"
ros2 lifecycle set /planner_server configure && ros2 lifecycle set /planner_server activate
ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
  "{goal: {header: {frame_id: map}, pose: {position: {x: X, y: Y}, orientation: {w: 1.0}}}, planner_id: GridBased, use_start: false}"
```

Tunel wokół owalu (dalej niż 0,30 m od owalu nieprzejezdne):

```bash
python3 "$P/scripts/oval_reference_path.py"      # publikuje owal na /track_path
python3 "$P/scripts/generate_oval_costmap.py"    # zapisuje map03_oval
ros2 run nav2_map_server map_server --ros-args -r __node:=oval_map_server -p yaml_filename:="$P/maps/map03_oval.yaml" -p topic_name:=/oval_map
ros2 lifecycle set /oval_map_server configure && ros2 lifecycle set /oval_map_server activate
ros2 run nav2_planner planner_server --ros-args --params-file "$P/config/nav2_params_oval_costmap.yaml"
```

Wygładzanie owalu (przy działającym `oval_reference_path.py`):

```bash
ros2 run nav2_smoother smoother_server --ros-args --params-file "$P/config/constrained_smoother.yaml"
ros2 lifecycle set /smoother_server configure && ros2 lifecycle set /smoother_server activate
python3 "$P/scripts/test_constrained_smoother.py"
```

Konfiguracje RViz są w `Konfiguracje Rviz.zip`.

## Gdy coś nie działa

| Objaw | Co zrobić |
|---|---|
| brak pozycji z kamery | `./t265_start.sh` na Jetsonie, sprawdź kabel Ethernet |
| w `lsusb` jest Intel Myriad | wyjmij i włóż kamerę, tak jest po każdym restarcie RP4 |
| `ODMOWA STARTU` | auto nie stoi na taśmie albo ktoś zasłania LiDAR |
| zła data na RP4 | odczekaj ok. 2 minuty |
| auto buczy i nie rusza | słaba bateria silników |
| staje przed pustym miejscem | ktoś stoi przy torze, kamera widzi nogi |
| RP4 się restartuje | za słabe zasilanie, potrzebne 5 V / 3 A |

Nie uruchamiaj ręcznie `jetracer_bringup.launch.py`, robi to usługa. Drugi egzemplarz walczy o port LiDAR-a. Auto staje samo, gdy przez 0,3 s nie ma komend, odchyłka przekroczy 30 cm albo skan przestanie pasować do mapy.
