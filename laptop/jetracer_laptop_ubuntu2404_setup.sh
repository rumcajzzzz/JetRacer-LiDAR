#!/usr/bin/env bash
# Odtworzenie środowiska laptopa do wizualizacji JetRacer / ROS 2 Jazzy.
# Uruchomienie na nowym laptopie z Ubuntu 24.04: bash jetracer_laptop_ubuntu2404_setup.sh
set -euo pipefail

# Skrypt instalacyjny przeznaczony tylko dla Ubuntu 24.04.
source /etc/os-release
if [[ "${ID:-}" != "ubuntu" || "${VERSION_ID:-}" != "24.04" ]]; then
  echo "Błąd: wymagany jest Ubuntu 24.04 (wykryto ${PRETTY_NAME:-nieznany system})." >&2
  exit 1
fi

# Repozytorium 'universe' i narzędzia do konfiguracji repozytorium ROS 2.
sudo apt update
sudo apt install -y software-properties-common curl ca-certificates
sudo add-apt-repository -y universe

# Oficjalna metoda konfiguracji źródeł APT ROS 2 (ros2-apt-source).
ROS_APT_SOURCE_VERSION="$(curl -fsSL https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest | sed -n 's/.*"tag_name": "\([^"]*\)".*/\1/p')"
if [[ -z "$ROS_APT_SOURCE_VERSION" ]]; then
  echo "Nie udało się ustalić wersji ros2-apt-source." >&2
  exit 1
fi
curl -fL -o /tmp/ros2-apt-source.deb \
  "https://github.com/ros-infrastructure/ros-apt-source/releases/download/${ROS_APT_SOURCE_VERSION}/ros2-apt-source_${ROS_APT_SOURCE_VERSION}.noble_all.deb"
sudo dpkg -i /tmp/ros2-apt-source.deb

# Zestaw ROS 2, RViz2, Xacro, narzędzia developerskie i komunikacyjne.
sudo apt update
sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-xacro \
  ros-dev-tools \
  git openssh-client arp-scan picocom putty \
  python3-venv python3-pip

# Włączenie ROS 2 dla nowych terminali (nie dublujemy wpisu).
ROS_SOURCE_LINE='source /opt/ros/jazzy/setup.bash'
if ! grep -Fxq "$ROS_SOURCE_LINE" "$HOME/.bashrc"; then
  printf '\n# ROS 2 Jazzy\n%s\n' "$ROS_SOURCE_LINE" >> "$HOME/.bashrc"
fi

printf '\nInstalacja zakończona. Otwórz NOWY terminal i uruchom:\n'
printf '  ros2 --help\n  rviz2\n\n'
printf 'Aby zobaczyć tematy z Raspberry Pi, laptop i RPi muszą komunikować się w sieci ROS 2.\n'
