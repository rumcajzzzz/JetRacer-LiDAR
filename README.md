# JetRacer (LiDAR + T265)

Jazda po owalnym torze z omijaniem przeszkód. Raspberry Pi 4 liczy położenie i trasę (ROS 2, Nav2), Jetson Nano steruje silnikiem i serwem.

Instalator nie był jeszcze uruchomiony na aucie. Przy pierwszym razie trzymaj koła w powietrzu.

## Wymagania

- karta RP4 z obrazem od Olka: Ubuntu 24.04, ROS 2 Jazzy z Nav2 i SLAM Toolbox, colcon, tmux, `~/t265_ws`, użytkownik `rb_jetracer`
- karta Jetsona: JetPack 4.5, pakiet `jetracer`, librealsense 2.50
- kabel Ethernet między RP4 a Jetsonem: instalatory pytają o ustawienie adresów `10.0.0.1` i `10.0.0.2`
- Wi-Fi tylko do SSH i podglądu (nowa sieć: [Instrukcja.md](Instrukcja.md))

Wszystkie wersje i komendy instalacji: [WERSJE.md](WERSJE.md).

## Przed pobraniem repo

- RP4 i Jetson mają internet (Wi-Fi), oba pobierają repo z GitHuba
- laptop jest w tej samej sieci co one, żeby łączyć się przez SSH
- kabel Ethernet łączy RP4 z Jetsonem
- zegar na RP4 pokazuje dobrą datę (po włączeniu odczekaj ok. 2 minuty, inaczej `git clone` może się nie udać)

Jak podłączyć je do nowej sieci: [Instrukcja.md](Instrukcja.md), sekcja „Nowa sieć Wi-Fi”.

## Instalacja

Na karcie RP4 od Olka `~/ros2_ws` już istnieje, więc tylko je aktualizujemy (workspace zostaje ten sam):

```bash
cd ~/ros2_ws
git stash          # odkłada lokalne zmiany, ta w launchu jest już w repo
git pull https://github.com/rumcajzzzz/JetRacer-LiDAR.git main
./instaluj.sh
```

Gdy `~/ros2_ws` nie ma:

```bash
git clone --recurse-submodules https://github.com/rumcajzzzz/JetRacer-LiDAR.git ~/ros2_ws
~/ros2_ws/instaluj.sh
```

Na Jetsonie (`~/jetracer` to biblioteka NVIDII, więc repo idzie obok):

```bash
git clone https://github.com/rumcajzzzz/JetRacer-LiDAR.git ~/jetracer-lidar
bash ~/jetracer-lidar/jetson/instaluj.sh
```

## Jazda

Auto na taśmie startowej, T265 wpięta w Jetsona.

```bash
./t265_start.sh     # na Jetsonie
./start.sh          # na RP4, silniki stoją
./jazda.sh 3        # na RP4, 3 okrążenia, Ctrl+C zatrzymuje
```

## Opcje uruchamiania

Z laptopa (`laptop/jedz.sh`):

| Komenda | Co robi |
|---|---|
| `./jedz.sh mppi [N]` | jazda na MPPI, kamera na Jetsonie |
| `./jedz.sh rpp [N]` | jazda na RPP, kamera na Jetsonie |
| `./jedz.sh rp4-amcl [N]` | wszystko na RP4, AMCL, omijanie samym LiDAR-em |
| `./jedz.sh rp4-slam [N]` | wszystko na RP4, SLAM Toolbox, bez omijania |
| `./jedz.sh teleop` | jazda klawiszami |
| `./jedz.sh symulacja [rpp\|mppi]` | próba kontrolera bez silników |
| `./jedz.sh kamera jetson\|rp4` | przełączenie trybu po przełożeniu kabla T265 |
| `./jedz.sh stan` / `stop` / `koniec` | co działa / zatrzymanie jazdy / zatrzymanie wszystkiego |

`N` to liczba okrążeń (domyślnie 3). `--bez-przeszkod` wyłącza omijanie.

Na RP4:

| Komenda | Co robi |
|---|---|
| `./start.sh` | uruchamia LiDAR, lokalizację i Nav2, silniki stoją |
| `./start.sh rpp` / `mppi` | wybór kontrolera |
| `./start.sh stan` / `stop` | co działa / zatrzymanie wszystkiego |
| `./jazda.sh [N]` | jazda po owalu, restartuje AMCL |
| `./jazda.sh sprawdz` | tylko odczyt pozycji z AMCL, bez jazdy |
| `./jazda.sh stop` | łagodne zatrzymanie |
| `./tylko_rp4.sh mapa` / `zapisz NAZWA` | mapowanie SLAM-em i zapis mapy |
| `./tylko_rp4.sh slam` / `amcl` | przygotowanie jazdy na RP4 |
| `./tylko_rp4.sh jedz slam\|amcl [N]` | jazda na RP4 |
| `./t265_tryb.sh jetson\|rp4 [skala]` | gdzie jest kamera T265 |
| `./instaluj.sh --kalibracja` | nadpisuje owal z karty owalem z repo |

Opcje po `./jazda.sh [N]` idą do `owal_jazda.py`:

| Opcja | Domyślnie | Co robi |
|---|---|---|
| `--okrazenia` | 3 | liczba okrążeń |
| `--przeszkody 0` | 1 | wyłącza omijanie przeszkód |
| `--kamera 0` | 1 | omijanie bez kamery, tylko LiDAR |
| `--pas` | 0.25 | szerokość pasa, w którym szukane są przeszkody [m] |
| `--okno` | 1.8 | długość odcinka trasy przed autem dawana kontrolerowi [m] |
| `--brama 0` | 1 | wyłącza kontrolę miejsca startu (przy włączonej auto musi stać do 5 cm i 5° od zapisanego startu) |
| `--owal`, `--mapa` | `~/kalib/owal.json`, mapa pokoju | inne pliki trasy i mapy |

## Układ

```
├── src/       -> ~/ros2_ws/src   model auta, launch, konfiguracje, mapy
├── jazda/     -> ~ na RP4        (instaluj.sh kopiuje pliki płasko do ~)
│   ├── uruchamianie/   start.sh, jazda.sh, tylko_rp4.sh, t265_tryb.sh
│   ├── trasa/          jazda po owalu, objazd przeszkód, archiwum/ (etapy 05a, 06)
│   ├── kalibracja/     owal i kamera: skrypty, kalib/ (owal.json, t265.yaml)
│   ├── ustawienia/     Nav2 i AMCL, mapy/ (mapa pokoju)
│   ├── komunikacja/    mosty do Jetsona i T265, uslugi/ (systemd)
│   ├── podglad/        mapa na żywo
│   ├── pomiary/        jednorazowe pomiary
│   └── testy/          testy, symulacja, teleop
├── jetson/    -> ~ na Jetsonie   silnik, serwo, kamera T265
└── laptop/                       to samo z laptopa przez SSH
```

Dokumentacja, etapy prac, dziennik i pomiary są na gałęzi [`dokumentacja`](../../tree/dokumentacja).
