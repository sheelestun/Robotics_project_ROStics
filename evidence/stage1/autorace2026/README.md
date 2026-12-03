# AutoRace 2026 · этап 1

Проверка 30 ноября 2026 г. Ветка `competition` зависимости `virusapex/my_robot` обновлена с `32a6aae` на [`839f584`](https://github.com/virusapex/my_robot/tree/839f5844ac2348c4a67418f2d875c3a2af0c4ced). Новый запуск использует `autorace_2026.sdf`, модель `robocar` и `robocar_bridge.yaml`. ROS 2 Lyrical, Gazebo Sim 10.5.0, `ros_gz_sim` и `ros_gz_bridge` 3.0.9. Проверка зависимостей и сборка всех трёх пакетов прошли. [Вывод сборки](build.log)

## Запуск и проверка

В каждом терминале WSL зайди в контейнер и подключи ROS и workspace по [общей инструкции](../../../README.md#сборка).

Терминал 1 открывает трассу. Ожидаемый вывод — `Entity creation successful.`. [Лог запуска](launch.log)

```bash
ros2 launch robot_bringup autorace_2026.launch.py rviz:=false
```

Терминал 2 проверяет граф, два значения `/clock` и частоту потока. Останови `hz` через Ctrl+C после нескольких строк.

```bash
ros2 topic list -t
ros2 topic info /camera/image_raw -v
ros2 topic info /cmd_vel -v
ros2 topic info /sim/cmd_vel -v
gz topic -i -t /model/robocar/cmd_vel
ros2 topic echo /clock --once --qos-reliability best_effort
sleep 1
ros2 topic echo /clock --once --qos-reliability best_effort
ros2 topic hz /camera/image_raw --window 100
```

- На `/camera/image_raw` пришли кадры `640×480 rgb8`, издатель `ros_gz_bridge` с `BEST_EFFORT`. Камера настроена на 15 Гц симуляционного времени. По настенным часам получено 11,6–12,3 кадра/с.
- `/clock` вырос с 21,140 до 23,674 с. У записанных PNG возрастают метки кадров.
- `cmd_vel_adapter` подписан на `/cmd_vel` (`TwistStamped`) и публикует `/sim/cmd_vel` (`Twist`). Мост передаёт команду подписчику Gazebo на `/model/robocar/cmd_vel`. [Живой граф и измерения](live.log)

Терминал 3 открывает камеру.

```bash
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```

Проба привода со штатного старта в терминале 2. Координата X выросла с −1,420 до −1,260 м, Y осталась −1,740 м. После нулевой команды повторное измерение подтвердило останов. [Команды и позы](drive.log)

```bash
gz model -m robocar -p
ros2 topic pub --times 10 -r 10 /cmd_vel geometry_msgs/msg/TwistStamped \
  '{header: {frame_id: base_link}, twist: {linear: {x: 0.15}}}'
ros2 topic pub --times 3 -r 10 /cmd_vel geometry_msgs/msg/TwistStamped '{}'
gz model -m robocar -p
```

## Контрольные кадры

На [снимке Gazebo сверху](track-top.png) штатный старт находится внизу слева. Короткий участок для следующего этапа начинается ближе к концу зоны разгона. Прямая идёт вдоль +X, затем дорога поворачивает налево и выходит на прямую вдоль +Y. Финиш контрольного участка — перед первым жёлтым порогом.

| Кадр | Поза `(x, y, yaw)` в м и рад | Что видно |
|---|---|---|
| [Штатный старт](straight/01.png) | `(-1.42, -1.74, 0)` | Белая граница справа, жёлтая слева, красный светофор слева |
| [Старт короткого участка](short-start/01.png) | `(0.70, -1.74, 0)` | Обе границы и жёлтые поперечные штрихи зоны торможения |
| [Зона торможения](braking/01.png) | `(1.31, -1.74, 0)` | Цветной участок пола и край жёлтой линии на входе в поворот |
| [Ненадёжная разметка](turn/01.png) | `(1.86, -1.62, 0.60)` | Белая граница видна, жёлтая граница текущей полосы ушла влево. Есть белая стрелка и жёлтые линии соседних элементов |
| [Поворот с обеими границами](turn-inner/01.png) | `(1.86, -1.50, 1.04)` | Жёлтая граница слева, белая справа, белая стрелка между ними |
| [Выход на прямую](exit/01.png) | `(2.12, -1.03, π/2)` | Две кромки полосы и поперечные жёлтые пороги впереди |
| [Въезд к парковке](parking/01.png) | `(-1.50, 0.04, 0)` | Жёлтая граница прерывается у синих парковочных мест. Белая стрелка указывает прямо |
| [Стройка](work-zone/01.png) | `(0.28, 1.72, π)` | Оранжевые блоки с чёрными полосами частично перекрывают границы |

Каждая папка содержит три кадра. Запись велась с фиксированных поз. Для повтора используй сервис мира Gazebo и общий скрипт съёмки. [Метки кадров и позы](frames.log)

```bash
gz service -s /world/autorace_2026/set_pose/blocking \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 5000 \
  -r "name:'robocar' position:{x:1.86 y:-1.50 z:0.043} orientation:{z:0.49688014 w:0.86781918}"
sleep 1
python3 evidence/stage1/capture_rgb.py /tmp/autorace2026-turn --topic /camera/image_raw
gz service -s /world/autorace_2026/set_pose/blocking \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 5000 \
  -r "name:'robocar' position:{x:-1.42 y:-1.74 z:0.043} orientation:{w:1}"
```

Полное прохождение выбранного участка проверяется на этапе 3.
