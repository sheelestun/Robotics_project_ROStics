# AutoRace 2025 · этап 1

Для текущего симулятора см. [повторную проверку на AutoRace 2026](autorace2026/README.md).

Проверка 28 ноября 2026 г. в `~/autorace_ws` на ревизии `32a6aae4c5fe500725a14b8a30d532355950eab3` репозитория [virusapex/my_robot](https://github.com/virusapex/my_robot/tree/32a6aae4c5fe500725a14b8a30d532355950eab3). Использован существующий GPU-контейнер ROS 2 Lyrical в нативном Docker Engine WSL. Gazebo Sim 10.5.0, `ros_gz_sim` и `ros_gz_bridge` 3.0.9.

## Запуск

Сейчас workspace находится в корне `Robotics_project_ROStics`. Для подготовки чистого клона см. [сборку](../../README.md#сборка). Исторические логи ниже сохраняют пути первого запуска.

В начале **каждого** терминала Ubuntu WSL подключись к контейнеру с теми же доменом ROS и разделом Gazebo.

```bash
/opt/ros-course-docker/docker -H unix:///run/ros-course-docker.sock exec -it \
  --user 1000:1000 -e HOME=/work -e ROS_DOMAIN_ID=32 -e ROS2CLI_DISABLE_DAEMON=1 \
  -e GZ_PARTITION=autorace-demo-test -w /work/Robotics_project_ROStics ros-course-wsl-gpu bash
source /opt/ros/lyrical/setup.bash
source /work/Robotics_project_ROStics/install/setup.bash
```

Терминал 1 запускает Gazebo с исходным миром и штатной позой робота.

```bash
ros2 launch robot_bringup autorace_2025.launch.py rviz:=false
```

В терминале 2 проверь граф и данные. После нескольких строк частоты останови `hz` через Ctrl+C.

```bash
ros2 topic list -t
ros2 topic info /color/image -v
ros2 topic info /cmd_vel -v
gz topic -i -t /model/robot/cmd_vel
ros2 topic echo /clock --once --qos-reliability best_effort
ros2 topic hz /color/image --window 100
```

В терминале 3 открой окно камеры.

```bash
ros2 run rqt_image_view rqt_image_view /color/image
```

Ожидаемый результат подтверждён в [live.log](live.log) и [frames.log](frames.log).

- Мир `course` из `course.sdf` загрузился, робот появился в штатной позе. На [снимке Gazebo сверху](track-top.png) робот виден у стартовой клетки справа.
- RGB-камера `color_sensor_frame` настроена на 30 Гц симуляционного времени. В ROS пришли кадры `848×480 rgb8`. Измерение по настенным часам дало 16,5–18,0 Гц. Метки кадров и `/clock` росли.
- У `/cmd_vel` тип `geometry_msgs/msg/Twist`, подписчик ROS — `ros_gz_bridge`. В Gazebo есть подписчик `gz.msgs.Twist` на `/model/robot/cmd_vel`. При публикации `linear.x=0.15` за короткую пробу координата X выросла с 1,147 до 1,478 м, Y осталась −2,200 м. Затем отправлен нулевой `Twist` и возвращена штатная поза. См. [drive.log](drive.log).
- Gazebo вывел предупреждения SDF и сообщение GUI про ресурс `__default__`. Трасса, камера и привод прошли проверки выше. См. [launch.log](launch.log).

Для пересборки в этом контейнере достаточно `colcon build --symlink-install`. Перед сборкой с нуля ставили зависимости через `rosdep install --from-paths src --ignore-src --rosdistro lyrical --skip-keys ament_python -y` из корня workspace от root. Для `ament_python` отсутствует отдельное правило rosdep в этой среде, а Python-пакет собрался установленными инструментами. Результаты [проверки зависимостей](dependencies.log) и [сборки](verify-build.log).

Дополнительный запуск `colcon test` вернул код 5 для `referee_console`: пакет не содержит тестов. `colcon test-result` показал 0 тестов. Проверки этапа выполнены в живой симуляции.

## Повторная проверка после переноса

30 ноября 2026 г. в `Robotics_project_ROStics` с нуля собраны три пакета. Gazebo загрузил мир и создал робота. Скрипт съёмки получил три кадра `848×480 rgb8` с возрастающими метками времени, `/clock` тоже шёл. Подписчики `/cmd_vel` и `/model/robot/cmd_vel` обнаружены. После короткой команды `linear.x=0.15` и нулевого `Twist` координата X выросла с 1,150 до 1,500 м, Y осталась −2,200 м.

## Контрольные кадры

Каждая папка содержит три PNG из живого ROS-топика. Для заездов выбран участок справа вверху на снимке трассы. От стартовой клетки двигаться вдоль +X, повернуть налево в сторону +Y, закончить на следующей прямой перед дальнейшим изгибом. Позиции ниже в системе координат мира `course`. При установке `z = 0,08 м` модель оседает на покрытие. Кадры собраны с фиксированных поз.

- [Прямая](straight/01.png) · штатный старт `x=1.15, y=-2.20, yaw=0`. Жёлтая граница слева, белая справа.
- [Поворот](turn-inner/01.png) · `x=2.00, y=-2.03, yaw=0.82` рад. Видны обе границы, жёлтая у самого левого края.
- [Выход](exit/01.png) · `x=2.19, y=-1.63, yaw=π/2`. Справа знак перекрёстка с символом «Т» и тень поперёк дороги. Вдали видна соседняя петля.
- [Ненадёжная разметка](turn/01.png) · `x=2.08, y=-2.10, yaw=π/4`. В кадре различима только белая граница текущей полосы. Для этапа 2 это пример ожидаемого отказа по правилу двух границ.
- [Конусы](cones/01.png) · `x=2.07, y=0.23, yaw=π/2`. Оранжево-белые конусы стоят вдоль кромки и внутри полосы. Вдали виден автомобиль на соседнем участке.
- Дополнительные кадры показывают [вход в поворот](turn-entry/01.png), [дорогу после знака](junction/01.png) и [подъезд к клетчатой стартовой линии](tunnel/01.png).

Пример повторной съёмки поворота. Команды выполнять из второго терминала при запущенной симуляции. Изменение позы выполняет сервис Gazebo, описанный в [UserCommands](https://gazebosim.org/api/sim/10/classgz_1_1sim_1_1systems_1_1UserCommands.html).

```bash
gz service -s /world/course/set_pose/blocking \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 5000 \
  -r "name:'robot' position:{x:2.00 y:-2.03 z:0.08} orientation:{z:0.39860933 w:0.91712082}"
sleep 1
python3 evidence/stage1/capture_rgb.py /tmp/autorace-turn
gz service -s /world/course/set_pose/blocking \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 5000 \
  -r "name:'robot' position:{x:1.15 y:-2.20 z:0.08} orientation:{w:1}"
```

Codex подготовил окружение, выполнил проверки, сохранил данные и выбрал контрольные позы по снимку сверху и RGB-кадрам. Прохождение всего участка под управлением регулятора запланировано на этап 3.
