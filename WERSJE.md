# Wersje i instalacja

Wersje odczytane z działających kart 12.12.2026. Nic nie pobiera się samo. Komend instalacji nikt nie sprawdził na czystej karcie.

## Raspberry Pi 4

| Co | Wersja |
|---|---|
| Ubuntu Server (ARM64) | 24.04.5, jądro 6.8.0-1065-raspi |
| ROS 2 | Jazzy, ros-base 0.11.0 |
| Nav2 | 1.3.13 (constrained smoother 1.3.14) |
| SLAM Toolbox | 2.8.5 |
| xacro / robot_state_publisher / cv_bridge | 2.1.1 / 3.3.4 / 4.1.0 |
| Python: numpy / opencv | 1.26.4 / 4.6.0 |
| colcon / cmake / git / tmux | 0.3.0 / 3.28.3 / 2.43.0 / 3.4 |
| sllidar_ros2 | commit 3430009 (submoduł) |
| librealsense / realsense-ros | 2.51.1 / 4.51.1, z poprawkami pod Jazzy |

System wgrywa się na kartę ręcznie (Raspberry Pi Imager), użytkownik `rb_jetracer`.

Repozytorium ROS 2:

```bash
sudo apt update && sudo apt install -y software-properties-common curl
sudo add-apt-repository -y universe
V=$(curl -s https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | grep -F tag_name | awk -F\" '{print $4}')
curl -L -o /tmp/ros2-apt-source.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$V/ros2-apt-source_$V.$(. /etc/os-release && echo $VERSION_CODENAME)_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb
sudo apt update && sudo apt upgrade -y
```

Pakiety:

```bash
sudo apt install -y ros-jazzy-ros-base ros-jazzy-navigation2 ros-jazzy-nav2-bringup ros-jazzy-slam-toolbox \
  ros-jazzy-xacro ros-jazzy-cv-bridge ros-jazzy-image-transport ros-jazzy-diagnostic-updater \
  python3-colcon-common-extensions python3-rosdep python3-numpy python3-opencv tmux git cmake build-essential
```

apt instaluje najnowsze wersje, mogą być nowsze niż w tabeli.

Sterownik T265 (`~/t265_ws`): `instaluj.sh` sprawdza, czy istnieje. Przy jeździe kamera siedzi w Jetsonie, ale karta od Olka go ma. Na czystej karcie trzeba go zbudować z librealsense 2.51.1 i realsense-ros 4.51.1 z poprawkami, których nie ma w repo.

## Jetson Nano

| Co | Wersja |
|---|---|
| JetPack | 4.5.1 (L4T 32.5.2) |
| Python | 3.6.9 |
| CUDA / OpenCV (z JetPack) | 10.2.89 / 4.1.1 |
| numpy / Jetson.GPIO | 1.19.4 / 2.0.16 |
| adafruit servokit / pca9685 / motor | 1.3.4 / 3.3.6 / 3.3.0 |
| jetracer | z repo NVIDIA-AI-IOT |
| librealsense | 2.50.0 |

System: obraz JetPack 4.5.1 ze strony NVIDII na kartę SD, użytkownik `jetson`.

Sterowanie autem:

```bash
sudo apt install -y git python3-pip
pip3 install --user adafruit-circuitpython-servokit==1.3.4 adafruit-circuitpython-pca9685==3.3.6 adafruit-circuitpython-motor==3.3.0
git clone https://github.com/NVIDIA-AI-IOT/jetracer.git ~/jetracer
cd ~/jetracer && sudo python3 setup.py install
```

librealsense dla T265 (nowsze wersje nie obsługują tej kamery, kompilacja trwa długo):

```bash
sudo apt install -y cmake build-essential libssl-dev libusb-1.0-0-dev libudev-dev pkg-config python3-dev
git clone -b v2.50.0 https://github.com/realsenseai/librealsense.git ~/librealsense
cd ~/librealsense
sudo cp config/99-realsense-libusb.rules /etc/udev/rules.d/ && sudo udevadm control --reload-rules
mkdir build && cd build
cmake .. -DCMAKE_BUILD_TYPE=Release -DBUILD_PYTHON_BINDINGS=ON -DPYTHON_EXECUTABLE=/usr/bin/python3 \
  -DFORCE_RSUSB_BACKEND=ON -DBUILD_EXAMPLES=OFF -DBUILD_GRAPHICAL_EXAMPLES=OFF
make -j2 && sudo make install
```

Program kamery (`jetson/t265_jetson.py`) potrzebuje jeszcze `t265_scan.py` w `~/jetracer/notebooks/t265_scan/`. Jest w repo (`jetson/t265_scan/`, kod Norberta), `jetson/instaluj.sh` kopiuje go na miejsce.
