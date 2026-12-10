# JetRacer — instrukcja obsługi RP4

## 1. Połączenie z RP4

1. **USB–UART.** Podłącz adapter do RP4 i otwórz port szeregowy w PuTTY. Zaloguj się i połącz RP4 z tą samą siecią Wi-Fi co laptop.
2. **SSH.** Na laptopie uruchom `sudo arp-scan --localnet`. Odczytaj IP z wiersza z adresem MAC `e4:5f:01:48:5b:74`. Podstaw IP za `X.X.X.X` i połącz się. Login i hasło do przekazanego obrazu to `rb_jetracer`.

   ```bash
   ssh rb_jetracer@X.X.X.X
   ```

## 2. ROS 2 i kamera T265

Na RP4 wykonaj raz w każdej nowej sesji terminala, w której używasz ROS 2:

```bash
source ~/ros2_ws/install/setup.bash
P="$HOME/ros2_ws/src/jetracer_description"
```

T265 jest podłączona bezpośrednio do RP4. Przed bringup wpisz `lsusb`. Jeśli widzisz **Intel Myriad** lub nie ma kamery na liście, wypnij i wepnij USB do RP4, uruchom `rs-enumerate-devices` i ponownie sprawdź `lsusb`. Po poprawnej inicjalizacji kamera powinna być widoczna jako **Intel RealSense T265**.

## 3. Gdzie co jest

Na gotowym obrazie RP4 projekt jest w `~/ros2_ws`. Poniższe foldery znajdują się w `src/jetracer_description/`.

| Folder | Zawartość |
|---|---|
| `launch/` | Bringup obu czujników i modelu. Osobny launch samego modelu. |
| `config/` | Ustawienia SLAM, planera, map kosztów i wygładzania. |
| `maps/` | Zapisana mapa `map03_1` i gotowa mapa owalna `map03_oval`. |
| `scripts/` | Publikacja ścieżki owalnej, tworzenie mapy owalnej i test wygładzania. |
| `urdf/`, `meshes/` | Model robota i ramy TF czujników. |

W `src/` są też sterownik LiDAR-a `sllidar_ros2` i most UDP odometrii `jetracer_udp_bridge` dla wariantu z T265 na Jetsonie.

## 4. Moduły i topiki

| Moduł | Co robi |
|---|---|
| RPLIDAR | Publikuje skany na `/scan`. |
| RealSense T265 | Publikuje odometrię na `/camera/pose/sample`. |
| Model i TF | `/robot_description` zawiera model. `/tf` i `/tf_static` opisują położenie ramek robota i czujników. |
| SLAM Toolbox | Z `/scan` i TF buduje `/map`. Publikuje też TF `map → odom_frame`. |
| Map Server | Wczytuje YAML i PGM. Publikuje `/map` lub `/oval_map`, zależnie od konfiguracji. |
| Planner Server | Z mapy tworzy `/global_costmap/costmap`. Na żądanie `/compute_path_to_pose` oblicza ścieżkę metodą Smac Hybrid-A* i publikuje `/plan`. |
| Ścieżka referencyjna | `/track_path` zawiera zdefiniowany owal w ramie `map`. |
| Smoother Server | Przyjmuje ścieżkę przez akcję `/smooth_path` i zwraca wersję wygładzoną. |

### Skrypty w `scripts/`

| Skrypt | Co robi |
|---|---|
| `oval_reference_path.py` | Publikuje owal na `/track_path`. Owal jest przybliżeniem toru. Przed jazdą dopasuj go do rzeczywistego przebiegu toru. |
| `generate_oval_costmap.py` | Z `/map` i `/track_path` tworzy mapę owalu. Koszt rośnie wraz z odległością od ścieżki, a obszar dalej niż 0,30 m od niej jest oznaczany jako nieprzejezdny. Skrypt zapisuje YAML i dwa pliki PGM w `maps/`. |
| `test_constrained_smoother.py` | Wysyła `/track_path` do Smoother Servera. Publikuje `/test_oval_original` i `/test_oval_smoothed` do porównania w RViz. W tej próbie kontrola kolizji jest wyłączona. |

## 5. Tylko mapowanie

**Tor Waveshare.** Przed rozpoczęciem mapowania ustaw JetRacera w miejscu oznaczonym taśmą na planszy. Od tej pozycji startowej zależy położenie owalu `/track_path` na zapisanej mapie.

1. **Terminal 1 — bringup.** Launch uruchamia sterownik T265 z włączoną odometrią, sterownik RPLIDAR A1, model z `jetracer_model.launch.py` oraz statyczny TF `camera_pose_frame → base_link`.

   ```bash
   ros2 launch jetracer_description jetracer_bringup.launch.py
   ```

2. **Terminal 2 — SLAM.** W RViz na laptopie ustaw `Fixed Frame: map` i dodaj `Map` z `/map`. Przesuń pojazd po pokoju, żeby zebrać skany.

   ```bash
   ros2 launch slam_toolbox online_async_launch.py slam_params_file:="$P/config/slam_no_loop.yaml"
   ```

3. **Terminal 3 — zapis.** Zachowaj oba pliki mapy do kolejnych prób.

   ```bash
   ros2 run nav2_map_server map_saver_cli -f "$HOME/map_nowa"
   ```

### Rosbag — nagranie i odtworzenie przejazdu

Rosbag zapisuje wiadomości ROS 2. Można z niego odtworzyć przejazd i powtórzyć mapowanie bez ponownego poruszania robotem.

**Nagrywanie na RP4.** Po uruchomieniu bringup zacznij nagrywanie przed ruszeniem pojazdu. Jeśli chcesz zachować również gotową mapę z sesji SLAM, dopisz `/map` do listy topików.

```bash
ros2 bag record -o pokoj_przejazd --topics /scan /camera/pose/sample /tf /tf_static
# Po przejeździe zakończ nagrywanie przez Ctrl+C.
ros2 bag info pokoj_przejazd
```

**Powtórne mapowanie.** Zatrzymaj bringup na żywo. Uruchom SLAM z czasem odtwarzania, a w drugim terminalu odtwórz skany, odometrię i TF z nagrania.

```bash
# Terminal SLAM
ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:="$P/config/slam_no_loop.yaml" use_sim_time:=true

# Terminal odtwarzania
ros2 bag play pokoj_przejazd --clock --topics /scan /camera/pose/sample /tf /tf_static
```

Do samego planowania na gotowej mapie wystarczą pliki YAML i PGM wczytane przez Map Server (sekcja 6). Przed użyciem istniejącego rosbag sprawdź przez `ros2 bag info NAZWA_BAGA`, czy zawiera gotową `/map`, czy dane do ponownego mapowania.

## 6. Planowanie na zapisanej mapie

Poniższa procedura pokazuje planowanie od nieruchomej pozycji startowej do celu, bez uruchamiania czujników, SLAM ani napędu. W RViz ustaw `Fixed Frame: map`.

1. **Terminal 1 — mapa.** Wczytaj mapę pokoju zapisaną w sekcji 5. Jeśli chcesz użyć mapy z repo, podstaw `$P/maps/map03_1.yaml` jako ścieżkę do YAML-a.

   ```bash
   ros2 run nav2_map_server map_server --ros-args -p yaml_filename:="$HOME/map_nowa.yaml"
   ```

2. **Terminal 2 — aktywacja mapy.** W RViz dodaj `Map` z `/map`. Odczytaj współrzędne wolnego punktu startowego, w którym mieści się cały pojazd.

   ```bash
   ros2 lifecycle set /map_server configure
   ros2 lifecycle set /map_server activate
   ```

3. **Terminal 3 — pozycja startowa.** Podstaw współrzędne w metrach za `START_X` i `START_Y`. `--yaw 0` ustawia pojazd przodem w stronę dodatniej osi X mapy. Używaj tej statycznej transformacji w teście bez innego źródła TF dla `base_link`. Do jazdy potrzebna jest aktualizowana pozycja robota w mapie.

   ```bash
   ros2 run tf2_ros static_transform_publisher --x START_X --y START_Y --yaw 0 \
     --frame-id map --child-frame-id base_link
   ```

4. **Terminal 4 — Planner Server.** Wczytuje `/map` do globalnej mapy kosztów.

   ```bash
   ros2 run nav2_planner planner_server --ros-args --params-file "$P/config/nav2_params.yaml"
   ```

5. **Terminal 2 — aktywacja i cel.** W RViz dodaj `Map` z `/global_costmap/costmap` i `Path` z `/plan`. Podstaw współrzędne celu za `X` i `Y`.

   ```bash
   ros2 lifecycle set /planner_server configure
   ros2 lifecycle set /planner_server activate
   ros2 action send_goal /compute_path_to_pose nav2_msgs/action/ComputePathToPose \
     "{goal: {header: {frame_id: map}, pose: {position: {x: X, y: Y}, orientation: {w: 1.0}}}, planner_id: GridBased, use_start: false}"
   ```

W dotychczasowych próbach używano zapisanej mapy z rosbag. Powyżej Map Server udostępnia mapę z plików, dzięki czemu nagranie nie jest potrzebne.

## 7. Tunel wokół owalu do prób na torze

1. Ustaw JetRacera na oznaczeniu z taśmy na planszy Waveshare i zapisz mapę toru zgodnie z sekcją 5. Wczytaj ją jako `/map` i uruchom standardowy Planner Server jak w sekcji 6. W RViz obejrzyj bazową mapę kosztów.
2. Uruchom skrypt owalu w osobnym terminalu. Wyświetl `/track_path` na tle `/map` i dopasuj owal do toru przed generowaniem tunelu.

   ```bash
   python3 "$P/scripts/oval_reference_path.py"
   ```

3. Gdy `/map` i `/track_path` są dostępne, uruchom generator w drugim terminalu. Korzysta on z mapy bazowej `/map`. Wyniki nadpiszą `map03_oval.yaml` oraz powiązane pliki PGM.

   ```bash
   python3 "$P/scripts/generate_oval_costmap.py"
   ```

4. Uruchom drugi Map Server dla `/oval_map` i aktywuj go. Zatrzymaj standardowy Planner Server i uruchom go z konfiguracją owalną.

   ```bash
   # Terminal mapy owalnej
   ros2 run nav2_map_server map_server --ros-args -r __node:=oval_map_server \
     -p yaml_filename:="$P/maps/map03_oval.yaml" -p topic_name:=/oval_map

   # Terminal poleceń
   ros2 lifecycle set /oval_map_server configure
   ros2 lifecycle set /oval_map_server activate

   # Terminal planera
   ros2 run nav2_planner planner_server --ros-args --params-file "$P/config/nav2_params_oval_costmap.yaml"

   # Terminal poleceń
   ros2 lifecycle set /planner_server configure
   ros2 lifecycle set /planner_server activate
   ```

5. W RViz obejrzyj `/global_costmap/costmap` i ponów test planowania z sekcji 6. Mapa tunelu uwzględnia przeszkody z zapisanej mapy. Do testów z nowo ustawianymi przeszkodami dodaj aktualizację kosztów ze skanów `/scan`. Obie konfiguracje planera w repo mają warstwy statyczną i inflacji.

## 8. Wygładzanie ścieżki

Zostaw uruchomione Planner Server i skrypt publikujący `/track_path`. Uruchom Smoother Server, a potem skrypt testowy.

```bash
# Terminal Smoother Servera
ros2 run nav2_smoother smoother_server --ros-args --params-file "$P/config/constrained_smoother.yaml"

# Drugi terminal
ros2 lifecycle set /smoother_server configure
ros2 lifecycle set /smoother_server activate
python3 "$P/scripts/test_constrained_smoother.py"
```

W RViz dodaj widoki `Path` dla `/test_oval_original` i `/test_oval_smoothed`.

## 9. TODO

1. **Mapa pokoju.** Zmapować pokój, w którym będą prowadzone testy, i zapisać mapę zgodnie z sekcją 5. Podczas mapowania warto też nagrać rosbag z przejazdu.
2. **RP4 → Jetson.** Wysłać `steering` z RP4 po Ethernet i odebrać go na Jetsonie. Najpierw potwierdzić fizyczny skręt kół przy wyłączonym napędzie, potem sprawdzić sterowanie podczas krótkiej jazdy.
3. **Kontroler śledzenia.** Zacząć od Regulated Pure Pursuit (RPP). Na podstawie ścieżki i aktualnej pozycji kontroler wyznacza prędkość liniową i kątową. MPPI zostawić na później, po uruchomieniu i przetestowaniu punktów 4–5.
4. **Przeliczenie komend.** Na RP4 napisać skrypt przeliczający prędkość liniową i kątową na `steering` oraz `throttle` dla JetRacera.
5. **Jazda po ścieżce.** Przesłać oba sygnały do Jetsona, przetestować przejazd i dostroić kontroler.
6. **Tor z przeszkodami.** Przygotować mapę kosztów z tunelem według sekcji 7 i sprawdzić jazdę na rzeczywistym torze z przeszkodami.

Do punktów 2–5 wystarczy jako baza **zapisana mapa pokoju z jednego uruchomienia SLAM i globalny Planner Server**. Po uruchomieniu śledzenia można podać kontrolerowi `/track_path` z `oval_reference_path.py`. Przed próbą na torze dopasuj owal do jego rzeczywistego przebiegu.
