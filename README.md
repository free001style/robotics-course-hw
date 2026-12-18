# WildThumper с манипулятором Puma 560

Манипулятор Puma 560 в масштабе 1:4 жёстко закреплён на верхней площадке [WildThumper](https://github.com/asmaslov/ros2_ws). Движением платформы управляет ArduRover SITL по командам из MAVProxy. ROS 2 задаёт углы шести суставов через `ros_gz_bridge`.

[Видео демонстрации, 17 с](demo/demo.webm) · [Телеметрия](demo/telemetry.csv)

![WildThumper в RViz2 во время поворота. Справа видны команды MAVProxy и углы суставов](demo/turn.png)

## Сборка

Для Ubuntu 22.04 нужны [ROS 2 Humble Desktop](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) и [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/install_ubuntu/). Все команды выполняются из корня репозитория.

<details>
<summary>Установка зависимостей при первом запуске</summary>

После подключения репозиториев ROS и Gazebo установите мост для Harmonic и зависимости ArduPilot.

```bash
sudo apt update
sudo apt install git cmake build-essential python3-colcon-common-extensions \
  python3-numpy python3-pytest ros-humble-ament-cmake-pytest \
  ros-humble-ros-gzharmonic libgz-sim8-dev rapidjson-dev libopencv-dev \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev

./tools/build-sitl.sh --fetch-only
(cd 3rdparty/ardupilot && Tools/environment_install/install-prereqs-ubuntu.sh -y)
source ~/.profile
```

</details>

```bash
source /opt/ros/humble/setup.bash
./tools/build-sitl.sh
colcon build
```

## Запуск

В первом терминале запустите [симуляцию и RViz2](src/basic_robot/launch/wild_puma.launch.py). Когда Gazebo будет готов, скрипт автоматически запустит [ArduRover SITL и MAVProxy](sitl-start.sh).

```bash
./demo.sh
```

Во втором терминале подготовьте окружение ROS 2.

```bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1
```

В MAVProxy дождитесь инициализации IMU и EKF, затем включите ручной режим.

```text
rc 1 1500
rc 3 1500
mode MANUAL
arm throttle
```

После сообщения `ARMED` введите `rc 3 1580`. Когда платформа тронется, во втором терминале запустите движение манипулятора.

```bash
ros2 run basic_robot arm_demo
```

Манипулятор последовательно примет три заданные позы и вернётся в исходное положение. RViz2 показывает положение звеньев по данным `/joint_states`.

Для поворота введите в MAVProxy `rc 1 1590`, а через пару секунд — `rc 1 1500`.

Для остановки платформы и отключения приводов выполните в MAVProxy две команды.

```text
rc 3 1500
disarm
```

Для выхода нажмите `Ctrl+C`.

## Проверка

```bash
colcon test
colcon test-result --verbose
python3 tools/check_recording.py
```

Последняя команда проверяет по записи, что во время движения платформы работали все шесть суставов.

Чтобы проверить новый проезд, откройте третий терминал и настройте его так же, как второй. До начала движения запустите `ros2 run basic_robot verify_demo`. Узел выведет `PASS`, если зафиксирует одновременное движение платформы и манипулятора и получит актуальные данные TF.
