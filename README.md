# Wild Thumper с манипулятором Puma560

Лабораторная работа по интеграции ArduPilot Rover SITL и ROS 2. Составная модель использует шасси и конфигурацию Rover из [учебного рабочего пространства](https://github.com/asmaslov/ros2_ws/tree/1272d3ba9aa9325b5fa7db937400a5adbce5dc6e) и его Puma560 с шестью управляемыми осями. Исходные учебные пакеты и самостоятельная модель Puma560 сохранены.

## Сборка

Целевая среда — Ubuntu 22.04, ROS 2 Humble и Gazebo Harmonic. Подключите подписанные репозитории ROS 2 и OSRF по инструкциям для [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) и [Gazebo Harmonic](https://gazebosim.org/docs/harmonic/install_ubuntu/). Мост Harmonic для Humble поставляется OSRF. [Инструкция по совместимым пакетам](https://gazebosim.org/docs/harmonic/ros_installation/).

```bash
sudo apt install build-essential cmake pkg-config git python3-pip python3-venv \
  python3-colcon-common-extensions python3-numpy python3-lxml python3-dev \
  libxml2-dev libxslt1-dev ros-humble-ros-base ros-humble-example-interfaces ros-humble-xacro ros-humble-rviz2 \
  ros-humble-sdformat-urdf ros-humble-ros-gzharmonic gz-harmonic \
  libgz-sim8-dev rapidjson-dev libopencv-dev \
  libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev

source /opt/ros/humble/setup.bash
colcon build
./demo/build_sitl.sh
```

Команда `colcon build` собирает все пять ROS-пакетов. Скрипт `build_sitl.sh` использует commit-пины подмодулей и собирает отдельно библиотеку `libArduPilotPlugin.so` и бинарник `ardurover`. Gazebo разрешает меши относительно путей установленных пакетов, а RViz2 использует URI `package://basic_robot/…`.

Git-пакет можно распаковать командой `git clone -b codex/mobile-manipulator mobile-manipulator.bundle ros2_ws`. После клонирования из пакета команда сборки подтянет подмодули из их исходных репозиториев.

## Запуск и демонстрация

Из корня рабочего пространства

```bash
./gazebo-mobile-robot-start.sh
```

Скрипт загружает overlay и запускает Gazebo, мост, `robot_state_publisher`, RViz2 и Rover SITL. Для запуска без окон добавьте `gz_gui:=false rviz:=false`. На виртуальном экране airi-5 для Gazebo использован программный рендер `gz_gui_engine:=ogre`.

В отдельном терминале откройте консоль MAVProxy.

```bash
source .venv/bin/activate
mavproxy.py --master=tcp:127.0.0.1:5760 --sitl=127.0.0.1:5501
```

При ручном запуске используйте `./gazebo-mobile-robot-start.sh --manual-sitl`, затем запустите `./sitl-start.sh` во втором терминале. Второй скрипт запускает Rover с `wildthumper.parm` и открывает консоль MAVProxy.

Дождитесь сообщения `ArduPilot Ready` и инициализации EKF. Затем введите в MAVProxy

```text
mode manual
rc 1 1500
rc 3 1500
arm safetyoff
arm throttle
rc 3 1620
rc 1 1570
```

Пока платформа движется, подайте команды манипулятору из терминала ROS 2

```bash
source install/setup.bash
ros2 run basic_robot demo_arm.py
```

Сценарий задаёт две позы и возвращает манипулятор в нулевую. Достижение каждой позы проверяется по измеренным углам всех шести осей из Gazebo. Для разовой команды к отдельному шарниру используйте `ros2 topic pub --once /arm/j1/cmd_pos std_msgs/msg/Float64 '{data: 0.45}'`. Значения задаются в радианах.

Чтобы закончить движение, подайте в MAVProxy

```text
rc 3 1500
rc 1 1500
disarm
```

В RViz2 активны RobotModel и TF. Цепочку и показания можно проверить командами

```bash
ros2 topic echo --once /joint_states
ros2 run tf2_ros tf2_echo odom link7
```

## Модель, физика и контуры управления

- Цепочка крепления проходит через `base_link → top_chassis_link → puma_adapter → link1`. Два фиксированных соединения крепят переходную площадку толщиной 28 мм к верхней панели и основание Puma560 к площадке. Шесть поворотных суставов продолжают цепочку от `link1` до `link7`. Оси и ориентации взяты из исходного Puma560.
- Масштаб манипулятора равен 0,26. Линейные размеры масштабируются с коэффициентом *s*, массы с *s³*, а тензоры инерции с *s⁵* при сохранении плотности. Модель учитывает массу переходника и аккумулятора под площадкой. Предельные углы плеча и локтя ограничены, чтобы звенья проходили над корпусом.
- MAVProxy передаёт команды Rover SITL. Связь между Rover и `ArduPilotPlugin` использует JSON на UDP 9002. Модель сохраняет каналы 0 и 2 плагина и функции выходов SERVO1 и SERVO3 из `wildthumper.parm`. Этот контур задаёт скорости шести колёс.
- Мост ROS → Gazebo доставляет команды `std_msgs/msg/Float64` с `/arm/j1/cmd_pos` … `/arm/j6/cmd_pos` шести `JointPositionController`. Плагины прикладывают ограниченные моменты на суставах Puma. Обратный мост публикует реальные положения и скорости на `/joint_states`. Узел `robot_state_publisher` публикует локальные TF, а источник одометрии Gazebo обеспечивает `odom → base_link`. RViz2 и ROS-узлы визуализации используют `/clock` из симуляции.

## Проверки

```bash
source install/setup.bash
python3 demo/check_model.py
```

Геометрическая проверка контролирует дерево, наличие мешей, корректность собственных значений тензоров и статические запасы в 729 конфигурациях по диапазонам углов. Она проверяет просвет между подвижными частями Puma и палубой и запас проекции центра масс внутри прямоугольника опоры на ровной поверхности.

Для проверки с реальным Gazebo запустите стенд с SITL. Во втором терминале, без открытой сессии MAVProxy, выполните

```bash
source install/setup.bash
source .venv/bin/activate
python3 demo/verify.py
```

Сценарий использует настоящую консоль MAVProxy и одновременные команды ROS 2. Он проверяет наличие TF до `link7`, перемещение и поворот базы, крен и тангаж, а также движение шарниров в тот же интервал, когда база едет.

Измерения контрольного прогона приведены в [результатах проверки](demo/RESULTS.md).
