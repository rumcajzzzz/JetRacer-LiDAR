# JetRacer, podejście 2 (LiDAR + T265)

Mały samochód na platformie Waveshare jeździ sam po owalnym torze i omija przeszkody. W odróżnieniu od podejścia 1 (kamera i sieci neuronowe) położenie bierze się tu z mapy i LiDAR-u, a trasę śledzą kontrolery z ROS 2.

Ostatni przejazd: 10 okrążeń na MPPI z przestawianymi butelkami.

## Sprzęt

Raspberry Pi 4 (8 GB) – Ubuntu 24.04 Server, ROS 2 Jazzy. Tu dzieje się całe planowanie: AMCL liczy położenie na gotowej mapie, nasz węzeł `owal_jazda.py` układa trasę po owalu i objazdy, a kontroler z Nav2 (Regulated Pure Pursuit albo MPPI z modelem Ackermanna) zamienia ją na prędkość i skręt. Do testów był też SLAM Toolbox. Łączymy się przez SSH, programy startują jako usługi systemd.

NVIDIA Jetson Nano (4 GB) – JetPack 4.5, biblioteka `jetracer`. Odbiera komendy z RP4 i steruje silnikiem oraz serwem (`cmd_receiver.py`, bez ROS). Gdy przez 0,3 s nic nie przychodzi, zatrzymuje auto. Obsługuje też kamerę.

RPLIDAR A1M8 – skan 2D w sterowniku `sllidar_ros2`. Służy do położenia na mapie i wykrywania przeszkód.

Intel RealSense T265 – odometria wizualno-inercyjna (librealsense). Z obrazu stereo Jetson liczy też dysparycję (OpenCV SGBM) i robi z niej drugi skan, który widzi przeszkody niższe niż LiDAR.

Waveshare JetRacer AI Kit – podwozie ze skrętem jak w samochodzie, promień skrętu ok. 0,31 m. Silniki mają osobną baterię 3S, do jazdy musi mieć ponad 11 V.

Łączność – RP4 i Jetson są spięte kablem Ethernet (10.0.0.1 i 10.0.0.2), dane idą po UDP: komendy na porcie 5005, pozycja z kamery na 5006, skan z kamery na 5007. Laptop łączy się z nimi przez Wi-Fi.

## Co zrobiliśmy

Zespół: Olek, Norbert, Marcel. Dzień po dniu w `Dzienniczek.txt`.

### Olek (16.10 - 10.12): platforma, mapowanie i planowanie

- model JetRacera w Inventorze, drukowane mocowania LiDAR-u i RP4, złożenie i poprawki mechaniki (układ Ackermanna, zderzak, `steering_offset`)
- Ubuntu 24.04 i ROS 2 Jazzy na RP4, `sllidar_ros2`, librealsense 2.51.1 i realsense-ros 4.51.1 pod Jazzy
- model robota w URDF/Xacro, siatki STL, pomierzone transformacje czujników, plik launch
- SLAM Toolbox, testy na rosbagach, usunięcie skoków mapy, mapa toru
- Nav2 ze Smac Hybrid-A*, owal jako `/track_path`, mapa kosztów z tunelem, Constrained Smoother, porównanie RPP i MPPI
- zwymiarowana plansza Waveshare, konfiguracje RViz

### Norbert i Marcel (06.11, 11.12 - 12.12): kamera i jazda po torze

- chmura punktów z mapy dysparycji kamery T265
- odometria na Jetsonie
- przesyłanie obu po UDP na RP4 i skrypty robiące z nich węzły ROS 2
- most UDP z RP4 do Jetsona, sterowanie silnikiem i serwem, zatrzymanie przy braku komend
- pomiar minimalnego gazu i promienia skrętu
- mapa pokoju, kalibracja położenia owalu z 8 butelek
- lokalizacja AMCL (SLAM Toolbox wyjeżdżał poza linię)
- omijanie przeszkód i STOP, fuzja LiDAR-u z kamerą
- kontrolery RPP i MPPI z Nav2
- 10 okrążeń z przestawianymi butelkami, tabele w `pomiary/`

## Układ repo

Folder `rp4/` to odbicie katalogu domowego Raspberry Pi (`/home/rb_jetracer`), a w nim `ros2_ws/` to workspace ROS 2.

```
├── rp4/                              /home/rb_jetracer
│   ├── ros2_ws/                        workspace ROS 2 (Olek)
│   │   └── src/
│   │       ├── jetracer_description/     config, launch, maps, scripts, urdf, meshes
│   │       ├── jetracer_udp_bridge/      t265_odom_bridge.py
│   │       └── sllidar_ros2/             submoduł Slamtec
│   ├── *.py *.sh *.yaml *.html         jazda po owalu i omijanie przeszkód
│   ├── kalib/                          owal, ustawienia T265
│   ├── mapy/                           mapa pokoju
│   └── uslugi/                         na karcie w /etc/systemd/system
├── jetson/       sterowanie silnikiem i serwem, kamera T265
├── laptop/       wgranie i uruchomienie z laptopa
├── archiwum/     kod z kolejnych etapów, tak jak wtedy wyglądał
├── pomiary/      tabele z przejazdów
└── bin/          konfiguracje RViz, wersje systemów
```

Tylko na karcie, poza repo: `t265_ws/` (sterownik realsense-ros), `logi/`, `slam_bags/` i `etapy/05a`, `etapy/06` (to kopie z `archiwum/`, wgrywa je `laptop/wgraj.sh`).

## Etapy

W każdym folderze w `archiwum/` są tylko pliki dodane albo zmienione w tym etapie.

| Etap | Co się udało |
|---|---|
| 01 most | komenda z RP4 rusza kołami |
| 02 napęd | minimalny gaz i promień skrętu |
| 03 mapa | mapa pokoju, jazda klawiszami |
| 04 owal | położenie toru z 8 butelek |
| 05a SLAM | okrążenia ze SLAM Toolbox, wyjeżdżał poza linię |
| 05b AMCL | 3 równe okrążenia |
| 06 LiDAR | omijanie przeszkód i STOP |
| 07 kamera | T265 przeniesiona na Jetsona |
| 08 fuzja | skan z kamery razem z LiDAR-em |
| 09 przeszkody | wiele przeszkód na torze |
| 10 MPPI | drugi kontroler obok RPP |

## Uruchomienie

```
cd laptop
./polacz.sh klucz
./wgraj.sh
./jedz.sh mppi 3
```

Całość krok po kroku, z drzewkiem możliwości: [Instrukcja.md](Instrukcja.md).
