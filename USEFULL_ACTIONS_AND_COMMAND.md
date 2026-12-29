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

## Физический робот robocar (Orange Pi + Pixhawk micro-ROS)

Полный профиль и ограничения — [документ платформы](docs/real-track-platform.md). Все команды на роботе выполняются в окружении:

```bash
source /opt/ros/lyrical/setup.bash
source /home/orangepi/ardu_ws/install/setup.bash
export ROS_DOMAIN_ID=23 ROS2CLI_DISABLE_DAEMON=1
```

### Офлайн-тесты реальных контроллеров (на ноутбуке, без ROS)

```bash
python3 -m pytest -q tools/real_robot/tests
```

Ожидается `10 passed` (unit-тесты чистых ядер и 4 сценарных мок-прогона: спринт/тормоз, доводка, светофор с отказами камеры, реактивный объезд с запретом взвода на небезопасном старте). [Код и описание](tools/real_robot/README.md)

### Развёртывание и проверка без движения моторов

На роботе должен работать один `micro_ros_agent` (`serial --dev /dev/ttyS3 -v 2`) — после перезагрузки сам не стартует. Затем с ноутбука:

```bash
tools/real_robot/deploy_to_robot.sh orangepi@<IP_ROBOTA>
ssh orangepi@<IP_ROBOTA> /home/orangepi/run_sprint_real.sh --check-only
```

Ожидается `DEPLOY_OK` и в JSON `CHECK_ONLY_RESULT`: `hold_disarm_verified: true`, `armed: false`, `mode: 4`, `ARMING_SKIPCHK: 0`, `prearm: "true"`, свежий `scan_age_s`, `camera_ok: true`. Если `prearm` равен `"false"` при `Hold+Disarm` — нажать один раз маленькую красную кнопку Safety на кронштейне корпуса. `ARMING_SKIPCHK` не менять.

### Проверка знака поворота на текущей прошивке (после перепрошивки / перезагрузки)

Нужны свободные `~1,5 м` впереди (две короткие дуги вперёд, лидар не нужен). На роботе:

```bash
python3 /home/orangepi/calib_turn_sign.py
```

Ожидается `/home/orangepi/calib_turn_result.json`: в `pos_w` (`w_cmd = +0,5`) `mean_w_meas_late > 0` (около `+0,55…+0,69`), сырой гироскоп `mean_gyro_z_imu_late < 0`, сдвиг фона в камере вправо. [Эталон](evidence/real-track/calib_turn_result.json)

### Станция 1 (светофор) + станция 2 (спринт и тормоз)

На ноутбуке запустить светофор (один из вариантов, оба слушают HTTP-порт `18765`):

```bash
python3 tools/real_robot/traffic_light_screen.py
# или: python3 tools/real_robot/run_tl_web.py
```

На роботе выполнить (из `/home/orangepi`, подключив окружение ROS):

```bash
./run_sprint_real.sh --light-test --sprint 0.45 --brake-target 1.4 \
  --light-url http://<IP_НОУТБУКА>:18765 --out-prefix /home/orangepi/light_ok
# либо полный спринт 2,7 м без светофора:
./run_sprint_real.sh --sprint 0.5 --brake-target 2.7 --out-prefix /home/orangepi/sprint3
```

Ожидаемый результат проверенных пресетов: `stop_reason=station2_done`, `hold_disarm=True`, `skip_end=0.0`. В `light-test` светофор `5/5` (смещение `1,4 мм`, старт после камерного зелёного), выдержка тормоза `~1,24 с`. В полном спринте остановка около `2,70 м` с выдержкой `~1,24 с` (`6/6` по физическому критерию стоянки). Пояснение разницы с `ptp 3 мм` на EKF — [в документе](docs/real-track-platform.md#особенность-проверки-остановки-по-score_trialpy-на-ekf-одометрии).

### Объезд препятствий слева (проверенный пресет конкретной расстановки)

Пресет `avoid_v5` работает для расстановки с чёрной сумкой на `S≈0,77 м`, бирюзовой сумкой на `S≈1,22 м` и вертикальной красной коробкой на `S≈1,64 м`. На другой расстановке пересчитать `knots` и `extra-boxes` по свежему скану или запускать реактивный режим для лидарно-видимых блоков без `--fixed-knots`. На роботе в `/home/orangepi`:

```bash
./run_obstacle_real.sh \
  --fixed-knots "0,0;0.2,0;0.64,0.32;0.96,0.32;1.22,0.16;1.6,0.25;2.3,0.25" \
  --extra-boxes "0.68,0.85,-0.04,0.11;1.54,1.74,-0.15,0.05;1.16,1.33,0.42,0.56" \
  --v-cruise 0.18 --min-start-front-clear 0.45 \
  --live-clear-stop 0.03 --extra-box-slow 0.055 --extra-box-stop 0.035 \
  --no-cam-guard --out-prefix /home/orangepi/avoid_v5
```

Ожидается `stop_reason=avoidance_complete`, `final_s` около `2,33 м`, `min_live_body_clearance_m` около `0,055 м`, `hold_disarm=True`, `skip_end=0.0`. Карты и кадры см. в [evidence](evidence/real-track/obstacle_avoid_left_v5/).

### Полный круг AutoRace 2026 на реальном роботе (`tools/real_robot/full_course/`)

Офлайн-проверка на ноутбуке без ROS и без робота (из корня репозитория):

```bash
python3 -m pytest tools/real_robot/tests/ -q
python3 -B tools/real_robot/full_course/codex_guard_check.py
```

Ожидается `18 passed` и JSON от чекера, где у всех 9 `cases` значение `"passed": true`. Тесты включают 4 закрытых кинематических круга с судьёй `score_trial.py` (ожидается `score=50`, `verified=True`) и проверку патчей.

Развёртывание файлов на робота без взвода моторов (скрипт отказывается работать, если сейчас идёт заезд или чужой `machine-id`):

```bash
./tools/real_robot/full_course/deploy_full_course.sh orangepi@<IP_ROBOTA>
```

Ожидается `deploy complete; backup dir on robot: /home/orangepi/full_course_deploy_backup_...`. Бэкап заменённых файлов сохраняется на борту.

Пуск и мягкий останов на трассе — **только после явной команды Глеба/оператора «го» и проверки постановки/Safety**:

```bash
# быстрый пуск (сам останавливает старые раннеры и снимает STOP_TRACK_FULL)
ssh orangepi@<IP_ROBOTA> "python3 /home/orangepi/fast_go_kimi.py"

# если задалось явно измеренное положение зелёной линзы на текущей постановке:
ssh orangepi@<IP_ROBOTA> "python3 /home/orangepi/fast_go_kimi.py --green-box x0,y0,x1,y1"

# мягкий штатный стоп (ядро остановит, разрядит и сделает Hold+Disarm)
ssh orangepi@<IP_ROBOTA> "touch /home/orangepi/STOP_TRACK_FULL"
```

Ожидаемые строки при успешном пуске: `PREARM_TRUE_ARMING_SKIPCHK_0`, `COUNTDOWN`, `RACE_STATE SPRINT ... green=True` (при зелёном светофоре; при красном робот ждёт в `WAIT_GREEN`). При `WAITING_PREARM_PRESS_SAFETY` нажать маленькую красную кнопку Safety. По окончании проверять `hold_disarm=True` и `skip_end=0.0`. Подробнее о хэшах, патчах и ограничении шлагбаума — в [README полного круга](tools/real_robot/full_course/README.md).
