# Локальная проверка AutoRace 2026 на Jazzy

Среда — ROS 2 Jazzy, Gazebo Sim 8.15.0 (Harmonic) и `my_robot` на ревизии `6422b6f069e86c0125b67d6358e99c36fb731168`. Собрались четыре пакета. `colcon test` с pytest выполнил 32 теста без ошибок и пропусков.

## Калибровка датчиков

До исправления скрипт сравнивал системное время порядка `1,8 × 10⁹` с меткой камеры около `20,4` с. Свежий кадр был отвергнут. Параметр `use_sim_time` переводит часы ноды калибровки на `/clock`. Ограничение ожидания по монотонным часам сохранилось.

В первом терминале из корня workspace запусти стенд.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=173 GZ_PARTITION=autorace-calibration-local
ros2 launch robot_bringup autorace_2026.launch.py rviz:=false \
  'gz_args:=-r -s --headless-rendering autorace_2026.sdf'
```

Во втором терминале также начни из корня workspace.

```bash
source /opt/ros/jazzy/setup.bash
source install/setup.bash
export ROS_DOMAIN_ID=173 GZ_PARTITION=autorace-calibration-local
repo_dir="$PWD"
cd "$(mktemp -d)"
python3 "$repo_dir/tools/check_course_sensors.py"
```

Скрипт сохраняет в `probe/` по кадру для трёх сигналов светофора, двух вариантов расстановки блоков, двух вариантов парковки и обоих положений шлагбаума. Все девять кадров получены, для каждого также получены скан и показание IMU.

На проверенном хосте принудительная установка `LIBGL_ALWAYS_SOFTWARE=1` приводила к падению Gazebo в EGL. С системным выбором рендера в этой же среде камера и лидар заработали.
