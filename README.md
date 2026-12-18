# Wild Thumper с манипулятором Puma560

Wild Thumper управляется через ArduPilot Rover SITL и MAVProxy, а шесть суставов Puma560 — через ROS 2. Основа проекта — [учебное рабочее пространство ROS 2](https://github.com/asmaslov/ros2_ws/tree/1272d3ba9aa9325b5fa7db937400a5adbce5dc6e).

## Сборка

Для сборки нужны Ubuntu 22.04, ROS 2 Humble и Gazebo Harmonic. Подключите репозитории ROS 2 и OSRF. Пакет моста для этой пары версий называется `ros-humble-ros-gzharmonic`. [Установка ROS 2](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) · [Установка Gazebo](https://gazebosim.org/docs/harmonic/install_ubuntu/) · [Совместимость версий](https://gazebosim.org/docs/harmonic/ros_installation/)

```bash
sudo apt install build-essential cmake pkg-config git python3-pip python3-venv \
  python3-colcon-common-extensions python3-numpy python3-lxml python3-dev \
  libxml2-dev libxslt1-dev ros-humble-ros-base ros-humble-example-interfaces \
  ros-humble-xacro ros-humble-rviz2 ros-humble-sdformat-urdf \
  ros-humble-ros-gzharmonic gz-harmonic libgz-sim8-dev rapidjson-dev \
  libopencv-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev

source /opt/ros/humble/setup.bash
colcon build
./demo/build_sitl.sh
```

`build_sitl.sh` подтягивает закреплённые версии подмодулей и собирает `ArduPilotPlugin` и Rover SITL. Если проект передан в виде Git bundle, его можно клонировать командой `git clone -b codex/mobile-manipulator mobile-manipulator.bundle ros2_ws`.

## Запуск

Выполните из корня проекта.

```bash
./gazebo-mobile-robot-start.sh
```

Команда запускает Gazebo, Rover SITL, мост ROS 2, `robot_state_publisher` и RViz2. Добавьте `gz_gui:=false rviz:=false` для запуска без окон. На виртуальном экране airi-5 для Gazebo использовался режим `gz_gui_engine:=ogre`.

Чтобы открыть консоль MAVProxy, выполните в отдельном терминале.

```bash
source .venv/bin/activate
mavproxy.py --master=tcp:127.0.0.1:5760 --sitl=127.0.0.1:5501
```

Для раздельного запуска используйте `./gazebo-mobile-robot-start.sh --manual-sitl`, затем запустите `./sitl-start.sh` во втором терминале. Он поднимет Rover с `wildthumper.parm` и откроет MAVProxy.

## Демонстрация

Дождитесь `ArduPilot Ready` и сообщения EKF об установке начала координат (`origin set`). В MAVProxy выполните команды по порядку. Перед подачей газа дождитесь `Throttle armed`.

```text
mode manual
rc 1 1500
rc 3 1500
arm safetyoff
arm throttle
rc 3 1620
rc 1 1570
```

Пока база едет, запустите движение руки из терминала ROS 2.

```bash
source install/setup.bash
ros2 run basic_robot demo_arm.py
```

Рука проходит две позы и возвращается в нулевую. Сценарий проверяет каждую позу по `/joint_states`. Чтобы задать угол одного сустава в радианах, используйте его топик команды.

```bash
ros2 topic pub --once /arm/j1/cmd_pos std_msgs/msg/Float64 '{data: 0.45}'
```

Для остановки введите в MAVProxy `rc 3 1500`, `rc 1 1500` и `disarm`. Состояние суставов и цепочку TF можно посмотреть в RViz2 или проверить из терминала.

```bash
ros2 topic echo --once /joint_states
ros2 run tf2_ros tf2_echo odom link7
```

## Модель и управление

Puma560 закреплён на верхней панели через переходник толщиной 28 мм. Линейные размеры уменьшены до 26% от исходных, массы масштабированы как *s³*, а инерция — как *s⁵*. В модели учтены массы переходника и аккумулятора под палубой. Диапазоны плеча и локтя ограничены с учётом просвета над корпусом.

Rover передаёт команды колёсам через `ArduPilotPlugin` по JSON на UDP 9002. Мост ROS 2 передаёт углы из `/arm/j1/cmd_pos` … `/arm/j6/cmd_pos` регуляторам Gazebo. Обратная связь поступает в `/joint_states`, а одометрия Gazebo задаёт TF `odom → base_link`. RViz2 и `robot_state_publisher` используют время симуляции из `/clock`.

## Проверки

```bash
source install/setup.bash
python3 demo/check_model.py
```

Скрипт проверяет дерево, меши, тензоры инерции и просвет над палубой. Для проверки одновременного управления запустите стенд с SITL. Во втором терминале выполните команды ниже. Сценарий сам откроет консоль MAVProxy.

```bash
source install/setup.bash
source .venv/bin/activate
python3 demo/verify.py
```

[Результаты измерений на airi-5](demo/RESULTS.md)
