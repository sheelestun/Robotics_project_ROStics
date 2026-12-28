**28 декабря.** [Панель, датчики и ограничения запуска](log/actions/2026-12-28-live.md). Старые инструкции запуска ниже не применять к текущему контроллеру.

# ROStics · передача физического робота AutoRace 2026

Снимок на 26 декабря 2026 года. Ветка [autorace-2026-sim](https://github.com/sheelestun/Robotics_project_ROStics/tree/autorace-2026-sim), код панели [6b78b60](https://github.com/sheelestun/Robotics_project_ROStics/commit/6b78b60). Инструкция для уже настроенного Orange Pi 5 с ROS 2 Lyrical и Pixhawk1 с ArduRover 4.7.2.

## Сообщение для нового чата

> Продолжи работу с реальным роботом ROStics. Прочитай этот файл и сначала проверь состояние по SSH без движения. На момент передачи работали NetBird, micro-ROS Agent, лидар, runtime, камера и веб-панель. На стенде колёса вращались. Поездка с кнопки по реальной трассе ещё не подтверждена. Первая задача — проверить на стартовой позиции распознавание обеих границ и реальную возможность тронуться при лимите runtime 0,1 м/с. Компенсация колёс исключена из активной схемы. Не запускай стендовые импульсы на полу. Перед Arm, enable_control, движением, перезагрузкой или изменением параметров получи отдельное актуальное подтверждение человека у робота. Не переноси старые разрешения в новый чат. Не занимай /dev/ttyS3 вторым процессом.

**Главное ограничение.** В панели реализовано следование по полосе и предварительное судейство. Не подтверждены старт с места под нагрузкой, остановочный путь и прохождение всей трассы. Алгоритмы объезда, парковки и финиша из Gazebo не подключены к физическому управлению. Наличие оценки за элемент не означает, что робот умеет его выполнять.

## 1. Где что находится

| Назначение | Адрес или путь |
|---|---|
| SSH по NetBird | `ssh orangepi@100.107.245.65` |
| Панель на ноутбуке | [http://100.107.245.65:8765/](http://100.107.245.65:8765/) |
| Разрешённый клиент управления | `100.107.134.113` через NetBird. Доступ Глеба по SSH сам по себе прав управления не даёт |
| Ноутбук | `~/Documents/Codex/2026-12-24/aleksey294-https-github-com-selestun-robotics/rosticks` |
| Эксперименты рядом с репозиторием | `../work/` на ноутбуке. Эти файлы не входят в Git |
| Рабочая панель Orange Pi | `~/rosticks-setup/monitor/`, запуск через `run.sh`, журнал `bench.jsonl` |
| Штатная ROS-сборка Orange Pi | `~/ardu_ws`, описание и ограничения в `~/ardu_ws/src/robocar_runtime/README.txt` |
| Копия Git на Orange Pi | `~/rosticks`, при проверке была на `349cdbc`. Обновление Git не обновляет запущенную панель |
| Отдельная экспериментальная сборка | `~/balance_ws`, выключена |
| Записи прежних агентов | `~/AGENTS.md`, `~/rosticks-setup/coordination.md`. Кими больше не ведёт работу |
| Восстановление панели | До добавления управления сохранены три файла в `~/rosticks-setup/monitor-review.jMXUzTy1/backup/` |

В момент проверки Wi-Fi компьютера робота был подключён к `AutoRace_2026` через `p2p0`, NetBird использовал `wt0`. Ethernet для этой сессии не требовался. Адреса и имена интерфейсов при следующем запуске проверь заново. Временный SSH-сокет из старого чата не нужен. Пароль вводит владелец в терминале.

### Подключения

- Pixhawk ↔ Orange Pi по UART3, `/dev/ttyS3`, 115200, один micro_ros_agent в tmux `robot:agent`. ROS_DOMAIN_ID=23. Не открывай этот UART из MAVLink, второго Agent или диагностического скрипта.
- Лидар SLLIDAR C1 на `/dev/ttyS0`, 460800, `/scan`, `laser_frame`. В Armbian включены `uart0-m2` и `uart3-m0`. По TF лидар развёрнут на 180° и расположен на 13 см позади оси. Физическую ориентацию сверь препятствием на неподвижном роботе.
- Камера `/dev/video0` через OpenCV, 640×480. Панель открывает камеру по запросу браузера. Отдельный ROS-топик изображения для панели не нужен. Не запускай второй захват.
- Micro-USB Pixhawk ↔ Orange Pi, обычно `/dev/ttyACM0`, нужен для прямой диагностики MAVLink и экспериментальных энкодеров. Штатный runtime и текущая веб-панель используют UART. При последней проверке USB **оставался подключённым**. Перед снятием обесточь привод и убедись, что у Pixhawk отдельное стабильное питание. После снятия заново проверь `/ap/status`, часы, EKF и PreArm. Восстановление без USB на трассе ещё нужно подтвердить.

## 2. Первая проверка без движения

На ноутбуке проверь сеть и войди на робота.

```bash
netbird status
ssh orangepi@100.107.245.65
```

В каждом новом терминале Orange Pi подготовь окружение и проверь уже работающие процессы.

```bash
source /opt/ros/lyrical/setup.bash
source ~/ardu_ws/install/setup.bash
export ROS_DOMAIN_ID=23
uptime
nmcli device status
netbird status
tmux list-windows -t robot
systemctl --user is-active rosticks-scan rosticks-web
fuser /dev/ttyS3 /dev/ttyS0
ros2 node list --no-daemon --spin-time 3
ros2 topic info /ap/cmd_vel
timeout 6 ros2 topic echo --once /ap/status
timeout 6 ros2 service call /ap/prearm_check std_srvs/srv/Trigger '{}'
timeout 6 ros2 service call /robocar/check_ready std_srvs/srv/Trigger '{}'
```

Ожидаемые узлы при полном запуске — `/ap`, `/sllidar_node`, `/robot_state_publisher`, `/robocar_runtime`, `/rosticks_monitor`. Отсутствие tmux или служб после перезагрузки возможно. Если всё уже работает, пропусти восстановление.

**Статус связи при передаче.** После успешной сверки по SSH повторное подключение и запрос веб-панели не прошли. Причина неизвестна. Сначала проверь питание, NetBird и uptime. Значения ниже относятся к последнему успешному чтению.

Последняя проверка показала `mode: 4` (Hold), `armed: false`, `flying: false`, `failsafe: []`. PreArm вернул `Vehicle is Armable`. При этом check_ready сообщил `Rover is Disarmed; Rover mode=4, expected Guided=15`. Это разные проверки. Первая говорит о допустимости армирования, вторая требует уже подготовленный Rover.

## 3. Восстановление после перезагрузки

Сессии tmux и службы systemd-run временные. Выполняй только недостающие шаги с отключённым питанием моторов. Не запускай вторые копии. Команды рассчитаны на Bash пользователя orangepi после раздела 2.

### Agent

Если UART свободен, нет процесса Agent и нет окна agent, запусти один экземпляр.

```bash
agent_cmd='source /opt/ros/lyrical/setup.bash && source ~/ardu_ws/install/setup.bash && export ROS_DOMAIN_ID=23 && exec ros2 run micro_ros_agent micro_ros_agent serial --dev /dev/ttyS3 -b 115200 -v 4'
if fuser /dev/ttyS3 || pgrep -x micro_ros_agent; then
    echo 'UART занят или Agent уже работает. Проверьте владельца.'
elif tmux has-session -t robot 2>/dev/null; then
    if ! tmux list-windows -t robot -F '#{window_name}' | grep -Fxq agent; then
        tmux new-window -d -t robot -n agent "$agent_cmd"
    fi
else
    tmux new-session -d -s robot -n agent "$agent_cmd"
fi
tmux capture-pane -pt robot:agent | tail -15
timeout 8 ros2 topic echo --once /ap/status
```

При `Initialising` (16) уже встречалось `No Mission. Can't set AUTO`. После загрузки и с согласия оператора на разоружённом роботе выбери Hold и проверь фактический режим.

```bash
ros2 service call /ap/mode_switch ardupilot_msgs/srv/ModeSwitch '{mode: 4}'
timeout 6 ros2 topic echo --once /ap/status
ros2 service call /ap/prearm_check std_srvs/srv/Trigger '{}'
```

Мигающая аппаратная Safety ранее давала `PreArm: Hardware safety switch`. Проверки не отключать. Постоянное свечение после действий оператора разрешало выходы. Не снимай блокировку только ради зелёного статуса.

### Лидар

Запускай при свободном ttyS0, отсутствии активной службы и другого издателя /scan.

```bash
ros2 topic info /scan
systemctl --user is-active rosticks-scan
fuser /dev/ttyS0
```

```bash
systemd-run --user --unit=rosticks-scan bash -c 'source /opt/ros/lyrical/setup.bash && source ~/ardu_ws/install/setup.bash && export ROS_DOMAIN_ID=23 && exec ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:=/dev/ttyS0 serial_baudrate:=460800 frame_id:=laser_frame scan_mode:=Standard inverted:=false angle_compensate:=true'
```

### EKF и runtime

```bash
timeout 6 ros2 topic echo --once /scan --field header
timeout 6 ros2 topic echo --once /ap/pose/filtered
timeout 6 ros2 topic echo --once /ap/twist/filtered
timeout 6 ros2 topic echo --once /ap/time
```

Проверь, что время растёт, поза неподвижного робота стабильна, скорости близки к нулю. Через MAVLink Inspector при наличии USB сверь GPS_GLOBAL_ORIGIN, EKF_STATUS_REPORT, LOCAL_POSITION_NED и оси NED→ENU. Для предыдущей сессии подтверждались origin, EKF3 IMU0, приём одометрии и согласованность координат. Не копируй старый origin вслепую. Наличие топика само по себе не подтверждает корректность оценки.

Только после проверки оценки и при отсутствии runtime запусти следующее окно. Флаг означает, что оператор уже проверил EKF. Управление при запуске выключено.

```bash
tmux new-window -d -t robot -n runtime 'source /opt/ros/lyrical/setup.bash && source ~/ardu_ws/install/setup.bash && export ROS_DOMAIN_ID=23 && exec ros2 launch robocar_runtime bringup.launch.py ap_estimator_verified:=true'
```

```bash
timeout 8 ros2 topic echo --once /odom --field header
timeout 5 ros2 run tf2_ros tf2_echo base_link laser_frame
ros2 service call /robocar/check_ready std_srvs/srv/Trigger '{}'
```

После сброса часов Pixhawk runtime может остаться в `invalidate`. Сначала останови управление, проверь Hold и Disarmed, заново проверь EKF. Только после этого заверши старый launch в окне runtime и подними его заново. Окно agent оставь работающим.

### Веб-панель

Запускай после появления адреса NetBird на роботе. Если служба уже активна, не запускай её повторно.

```bash
systemctl --user is-active rosticks-web || systemd-run --user --unit=rosticks-web bash "$HOME/rosticks-setup/monitor/run.sh"
systemctl --user status rosticks-web rosticks-scan --no-pager
```

На ноутбуке открой [панель](http://100.107.245.65:8765/). Проверка в обход системного HTTP-прокси с выводом без токена управления

```bash
curl --noproxy '*' -fsS --max-time 5 http://100.107.245.65:8765/state | python3 -c 'import json,sys; d=json.load(sys.stdin); print(d.get("status"), len(d.get("scan",[])), d.get("lane"), d.get("control",{}).get("reason"))'
```

Первый запрос /camera может дать 503 при прогреве. Если у 127.0.0.1:8765 ошибка 502, проверь прямой адрес NetBird, затем службы и IP клиента. Панель привязана к адресу робота, POST проверяет IP ноутбука и Origin. Не публикуй порт в интернет. Не отправляй содержимое control.token в чат.

## 4. Подготовка к реальному заезду

**Не выполняй этот раздел целиком как скрипт.** Первый запуск возможен только с человеком у машины, свободной трассой, исправным питанием и доступным физическим выключателем привода. Первую проверку направления, торможения и потери связи проведи на устойчивой подставке с вывешенными колёсами. На старте не оставляй кабель к ноутбуку.

1. В Hold и Disarmed открой панель. Проверь кадр, скан и наличие обеих линий. Детектор ищет жёлтую слева и белую справа. Последнее наблюдение на стенде — `lane: null`. Устрани причину до армирования. Проверь, что препятствие впереди действительно отображается сверху радара. Убери препятствие.
2. Убедись, что никто другой не публикует команды. В штатной схеме только панель публикует /cmd_vel, только runtime публикует /ap/cmd_vel. Проверь отсутствие стендовых процессов и альтернативных контроллеров.

```bash
ros2 topic info -v /cmd_vel
ros2 topic info -v /ap/cmd_vel
ros2 service call /ap/prearm_check std_srvs/srv/Trigger '{}'
```

3. Только по отдельному подтверждению оператора выбери Guided. Если запрос отклонён, не продолжай. Проверь Safety, отсутствие failsafe и повтори PreArm.

```bash
ros2 service call /ap/mode_switch ardupilot_msgs/srv/ModeSwitch '{mode: 15}'
timeout 5 ros2 topic echo --once /ap/status
ros2 service call /ap/prearm_check std_srvs/srv/Trigger '{}'
```

4. **Arm разрешает привод.** Только с явным разрешением человека на месте и готовностью немедленно обесточить моторы. Не выполнять по старому согласию из чата.

```bash
ros2 service call /ap/arm_motors ardupilot_msgs/srv/ArmMotors '{arm: true}'
```

5. Сразу проверь `mode: 15`, `armed: true`, `flying: true`, пустой failsafe и успешный check_ready. Поле flying в этой версии Rover отражает разрешение выходов. При отказе вернись к остановке.

```bash
timeout 5 ros2 topic echo --once /ap/status
ros2 service call /robocar/check_ready std_srvs/srv/Trigger '{}'
```

6. Оператор нажимает **Старт** и подтверждает движение в браузере. Панель сама запрашивает enable_control. Не дублируй этот запрос вручную. Держи вкладку активной, камеру включённой. При отсутствии движения нажми **Стоп**, проверь Hold и разоружи робота. Не поднимай лимиты для обхода проблемы.
7. Нажми **Стоп** до конца безопасного участка. Остановку и разоружение проверяй раздельно. Скачай предварительный результат до новой попытки.

### Остановка

При неожиданном движении или отсутствии подтверждения **сразу отключи питание моторов физически**. Браузер и SSH зависят от связи. Кнопка «Стоп» завершает сессию панели, отправляет ноль и запрашивает disable. Runtime должен перейти в Hold. Кнопка не гарантирует Disarm. Проверь статус. Для штатного завершения при доступном ROS следующие команды выполняются по одной с контролем ответа.

```bash
ros2 service call /robocar/enable_control std_srvs/srv/SetBool '{data: false}'
ros2 service call /ap/mode_switch ardupilot_msgs/srv/ModeSwitch '{mode: 4}'
ros2 service call /ap/arm_motors ardupilot_msgs/srv/ArmMotors '{arm: false}'
timeout 5 ros2 topic echo --once /ap/status
```

Конечное состояние — колёса неподвижны, режим 4, armed и flying равны false. Верни аппаратную блокировку по завершении. Не оставляй машину с разрешённым приводом.

## 5. Как устроена панель

- [server.py](tools/monitor/server.py) читает камеру, лидар и телеметрию. [index.html](tools/monitor/index.html) показывает данные, кнопки и скачивание результата. [race_control.py](tools/monitor/race_control.py) проверяет допуск и публикует TwistStamped в base_link. [judge.py](tools/monitor/judge.py) использует [score_trial.py](tools/score_trial.py).
- Схема движения — камера → [детектор](src/lane_controller/lane_controller/detector.py) → панель → /cmd_vel → robocar_runtime → /ap/cmd_vel → Pixhawk. Колёсной компенсации здесь нет. Лимиты runtime составляют 0,10 м/с и 0,30 рад/с, ускорения 0,25 м/с² и 0,75 рад/с².
- При активной сессии проверяются видимость полосы, кадр, цветовой сигнал светофора, скан, поза, скорость, статус и допуск runtime. Красный или жёлтый кандидат блокирует движение. Препятствие ближе 0,45 м от оси в коридоре ±0,23 м или менее трёх точек впереди также блокирует его. Распознавание цветов требует проверки при освещении трассы.
- Вкладка подтверждает связь каждые 0,2 с. После 0,8 с без подтверждения, потери допуска или 300 с сессии панель запрашивает остановку. Runtime отслеживает просрочку команды 0,3 с. Эти интервалы не определяют тормозной путь. При потере Agent локальные команды могут не дойти.
- Оценка до 50 баллов начинается с сессией движения. Начальная поза на виртуальной карте задаётся как (-1,42, -1,74, 0). EKF, распознанные объекты и путь сопоставляются с картой симулятора. Прочерк означает, что данных недостаточно. Дрейф, другая расстановка, свет и пропущенные до старта фазы светофора искажают результат. Это предварительная оценка, официальное судейство её не проверяло.

## 6. Что изменили и измерили

| Узел | Результат |
|---|---|
| ОС и связь | Установлены ROS 2 Lyrical, UART overlays, настроена работа через NetBird и Wi-Fi. Были обрывы после разряда и перезагрузки. Причина всех отключений не установлена |
| IMU | На втором акселерометре наблюдались около 17962 по трём осям. Отключён второй IMU, первый откалиброван в шести положениях. Снимок после проверки — INS_USE2=0, INS_ENABLE_MASK=1, EK3_IMU_MASK=1, ARMING_SKIPCHK=0. Резервного IMU теперь нет |
| Привод | SERVO1_FUNCTION изменён с 73 на 74 (правое), SERVO3_FUNCTION с 74 на 73 (левое). SERVO7_FUNCTION оставлен 73. Назначение физического выхода 7 и реле заднего хода дополнительно не проверялось |
| Направление | Оператор подтвердил вперёд для C и D. C — левое, энкодер 1, прирост 3,85 см. D — правое, энкодер 2, 7,55 см. Отдельные импульсы по 0,4 с при 50% |
| Настройки | MOT_THR_MAX поднят с 40 до 60. До 65% правую сторону не повышали. MOT_THR_MIN=0, MOT_PWM_TYPE=3, CRUISE_SPEED=2, CRUISE_THROTTLE=50, ATC_ACCEL_MAX=1. BATT_MONITOR=0 на момент замера. Ток и заряд по этим тестам неизвестны |
| Кабели и одометрия | После перестановки выходов колёса соответствуют счётчикам 1 и 2. Считанные WENC_POS_Y=+0,01 м и WENC2_POS_Y=−0,01 м требуют сверки с фактической геометрией. Колея со слов владельца 16–17 см. Настройки WENC не менялись |

Стендовые результаты ниже — приращения энкодеров на вывешенных колёсах. Скорость в таблице заданная. Значения не показывают путь по полу, фактическую мощность или безопасную скорость заезда.

| Команда | Время | Левое | Правое | Наблюдение |
|---|---:|---:|---:|---|
| 0,6 м/с напрямую в /ap/cmd_vel | 0,8 с | ~0 | ~0 | Пик выхода около 32% |
| 1,2 м/с напрямую | 0,8 с | ~0 | ~0 | Пик около 34% |
| 1,2 м/с напрямую | 2 с | 29,93 см | 21,16 см | Оба выхода достигли 1580 мкс |
| 0,1 м/с с фильтром | 0,55 с | 0 | 0 | Стендовый фильтр остановил попытку |
| До 1,2 м/с с экспериментальной коррекцией | 2 с | 36,86 см | 20,31 см | Коррекция достигла предела, правое запаздывало |

**Почему старт остаётся открытой задачей.** Движение получено на стенде при обходе штатного ограничения скорости в отдельном тесте. Веб-панель работает через runtime. Двухсекундный тест на 1,2 м/с не доказывает, что робот тронется с панели. Не переносить этот тест на пол. Причина разницы между колёсами не установлена. Проверить питание под нагрузкой, драйвер, механику и одометрию до дальнейшей настройки. Общий предел газа не является индивидуальным ограничением тока мотора.

[Экспериментальный фильтр](src/wheel_balance/README.md) сохранён отдельно по решению владельца не использовать его в заезде. После перезагрузки WHEEL_DISTANCE наблюдался около 1 Гц. Запрос USB-потока MAV_DATA_STREAM_EXTRA1 с частотой 10 Гц дал 20 сообщений за 2 с. Это временная настройка диагностики. Обычная панель её не требует.

## 7. Передача кода и проверка изменений

В репозитории есть симуляция, исходники панели и экспериментальный фильтр. Штатный runtime, прошивка, локальные рабочие каталоги и настройки ОС находятся на роботе. Клонирования одного репозитория недостаточно для чистой установки на новую плату.

```bash
git clone --branch autorace-2026-sim https://github.com/sheelestun/Robotics_project_ROStics.git rosticks
```

Если каталог уже существует, сначала выполни `git -C rosticks status -sb` и `git -C rosticks log -1 --oneline`. Не перетирай чужие правки. Сборка Gazebo описана в [главном README](README.md). Не запускай Gazebo в физическом домене 23. Материалы для передачи — [панель](tools/monitor/README.md), [отчёт по панели](log/actions/2026-12-26-monitor.md), [отчёт по энкодерам](log/actions/2026-12-26-wheel-balance.md).

Рабочая панель на Orange Pi использует локальные копии зависимостей под `~/rosticks-setup/monitor/assets/`, включая детектор, observations, score_trial и геометрию трассы. Перед обновлением сделай резервную копию. Сверяй также assets. Четыре файла server.py, judge.py, race_control.py и index.html в активной папке совпали по SHA-256 с локальным кодом 6b78b60. После изменения файлов перезапускай только веб-службу при остановленном разоружённом роботе. Один git pull в ~/rosticks действующую службу не обновит.

Проверка логики без привода на Orange Pi после подготовки ROS из раздела 2

```bash
(cd ~/rosticks-setup/monitor && python3 -m unittest -v test_race_control)
(cd ~/balance_ws && python3 -m unittest discover -s src/wheel_balance/test)
```

Проверены пять тестов панели с имитацией управления, шесть тестов фильтра и отдельный ROS-тест с псевдотерминалом. Живая панель отдала JPEG и сканы, отказала в старте без разметки. Реальная остановка с кнопки на ходу, баланс колёс под нагрузкой и полный заезд не проверялись.
