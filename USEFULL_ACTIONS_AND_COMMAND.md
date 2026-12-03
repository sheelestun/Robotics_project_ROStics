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

Ожидаем три пакета симулятора при сборке и `Entity creation successful.` при запуске. [Повторная проверка этапа 1](evidence/stage1/autorace2026/README.md)

## Камера и переход через мост

```bash
ros2 topic info /camera/image_raw -v
ros2 topic hz /camera/image_raw --window 100
ros2 run rqt_image_view rqt_image_view /camera/image_raw
```

Камера выдаёт `sensor_msgs/msg/Image` с `BEST_EFFORT`. Останови `hz` через Ctrl+C и открой просмотр. [Проверка привода и возврат на старт](evidence/stage1/autorace2026/README.md)
