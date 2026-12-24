# Полезные действия и команды

Команды ROS выполняются из корня workspace после входа в контейнер и подключения окружения по [README](README.md). В каждом терминале используй одинаковые `ROS_DOMAIN_ID` и `GZ_PARTITION`.

## Сборка и трасса

```bash
git status --short --branch
git -C src/my_robot rev-parse --short HEAD
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_bringup autorace_2026.launch.py rviz:=false
```

Ожидаем три пакета симулятора и `lane_controller` при сборке и `Entity creation successful.` при запуске. [Повторная проверка этапа 1](evidence/stage1/autorace2026/README.md)

## Камера и переход через мост

```bash
ros2 topic info /camera/image_raw -v
ros2 topic hz /camera/image_raw --window 100
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```

Камера выдаёт `sensor_msgs/msg/Image` с `BEST_EFFORT`. Останови `hz` через Ctrl+C и открой просмотр. [Проверка привода и возврат на старт](evidence/stage1/autorace2026/README.md)

## Детектор полосы

Офлайн из корня проекта на машине с OpenCV и NumPy.

```bash
PYTHONPATH=src/lane_controller python3 -m pytest -q src/lane_controller/test
PYTHONPATH=src/lane_controller python3 -m lane_controller.inspect_frame \
  evidence/stage1/autorace2026/turn-inner/01.png --output /tmp/lane-turn.png
PYTHONPATH=src/lane_controller python3 -m lane_controller.inspect_frame \
  evidence/stage1/autorace2026/turn/01.png --output /tmp/lane-missing-yellow.png
```

На первом кадре ожидается `valid=true` и `center_x=324`. На втором — `valid=false`, `yellow_missing` и пустой центр. Оба PNG показывают ROI и маски.

Проверка через colcon при подключённом ROS после сборки.

```bash
colcon test --packages-select lane_controller --python-testing pytest --event-handlers console_direct+
colcon test-result --test-result-base build/lane_controller --verbose
```

Ожидаем 32 успешных теста для детектора, регулятора и полного маршрута.

Запусти AutoRace в терминале 1, а ноду в терминале 2.

```bash
ros2 run lane_controller lane_controller --ros-args -p use_sim_time:=true
```

В третьем терминале проверь результат. Для просмотра выполни последнюю команду. После закрытия окна проверь параметры.

```bash
ros2 topic echo /lane_controller/status --once
ros2 topic info /cmd_vel -v
ros2 run rqt_image_view rqt_image_view /lane_controller/debug_image
```

На штатном старте статус `ok`, центр 316 px. Во время демонстрации детектора у `/cmd_vel` нет издателя. В окне видно RGB с ROI и двумя масками.

```bash
ros2 param set /lane_controller yellow_hsv_min '[15, 110, 100]'
ros2 topic echo /lane_controller/status --once
ros2 param set /lane_controller yellow_hsv_min '[14, 110, 100]'
ros2 param set /lane_controller sample_y 0.95
ros2 param get /lane_controller sample_y
```

Корректный HSV-порог принимается и следующий кадр даёт `ok`. Строка 0,95 вне ROI отклоняется. Сохраняется 0,53. [Команды для живого отказа и возврата](evidence/stage2/README.md)

## P-регулятор

После запуска AutoRace поставь робота на старт короткого участка из терминала проверки.

```bash
gz service -s /world/autorace_2026/set_pose/blocking \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 5000 \
  -r "name:'robocar' position:{x:0.70 y:-1.74 z:0.043} orientation:{w:1}"
```

Из отдельного терминала запусти режим управления.

```bash
ros2 run lane_controller lane_controller --ros-args -p use_sim_time:=true -p drive_enabled:=true
```

Робот начнёт движение при надёжной полосе. Наблюдай `ros2 topic echo /cmd_vel` и `ros2 topic echo /lane_controller/status`. Заверши ручной прогон после выхода на прямую, перед первым порогом. Для остановки точно на выходе и проверок камеры используй [автоматический сценарий](evidence/stage3/README.md#повтор-проверки).


## Сравнение P, PD, PI и PID

Собери workspace, запусти трассу и мост поз. Для одиночного заезда с базовым или выбранным профилем используй скрипт проверки.

```bash
python3 evidence/stage3/verify.py route --params-file src/lane_controller/config/p.yaml
python3 evidence/stage3/verify.py route --params-file src/lane_controller/config/selected.yaml
```

В конце ожидается `reached_exit=True`. Передача управления, запись графика, видео и полное сравнение описаны в [этапе 4](evidence/stage4/README.md).
