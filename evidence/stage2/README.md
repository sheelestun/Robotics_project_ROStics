# Этап 2 · детектор полосы

AutoRace 2026 на ревизии `839f584`. Проверено 30 ноября 2026 г. под ROS 2 Lyrical и OpenCV 4.10.0. [Сборка](build.log) · [Офлайн-тесты](offline.log) · [Итог colcon](colcon-test.log) · [Живая проверка](live.log)

## Контрольные кадры

- [Прямая](straight.png) · строка 254, жёлтая граница x=131, белая x=501, центр x=316 при цели x=320.
- [Поворот](turn-inner.png) · строка 254, жёлтая x=117, белая x=531, центр x=324 при цели x=320.
- [Пропавшая жёлтая граница](turn.png) · белая x=434, `yellow_missing`, центр отсутствует. В жёлтой маске остаётся другая разметка выше строки измерения.

На панелях есть исходник, ROI, строка измерения, границы, цель и обе HSV-маски. Семь тестов проверяют кадры обеих поз, пропадание жёлтой разметки на повороте и у парковки, поперечную разметку, недостаточную поддержку и диапазоны параметров. На кадрах стройки видимые границы на строке могут дать `ok`, даже когда впереди блок. Проходимость и поведение регулятора относятся к следующим задачам.

## Живой отказ

Запусти AutoRace и детектор по [командам демонстрации](../../USEFULL_ACTIONS_AND_COMMAND.md#детектор-полосы). Из третьего терминала переставь робота на контрольную позу, проверь статус, затем верни его на старт.

```bash
gz service -s /world/autorace_2026/set_pose/blocking \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 5000 \
  -r "name:'robocar' position:{x:1.86 y:-1.62 z:0.043} orientation:{z:0.29552021 w:0.95533649}"
sleep 1
ros2 topic echo /lane_controller/status --once

gz service -s /world/autorace_2026/set_pose/blocking \
  --reqtype gz.msgs.Pose --reptype gz.msgs.Boolean --timeout 5000 \
  -r "name:'robocar' position:{x:-1.42 y:-1.74 z:0.043} orientation:{w:1}"
sleep 1
ros2 topic echo /lane_controller/status --once
```

В живом прогоне подтверждён переход `ok → yellow_missing → ok`. После корректного обновления HSV приходили кадры `ok`. Строка 0,95 отклонена с сохранением 0,53. Debug-топик выдал RGB 1280×960. На `/cmd_vel` было 0 издателей. [Интерфейс пакета](../../src/lane_controller/README.md)
