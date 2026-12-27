# Robotics_project_ROStics

Командный проект AutoRace. Корень репозитория служит рабочей папкой ROS 2. Трасса AutoRace 2026 и модель robocar поступают из [virusapex/my_robot](https://github.com/virusapex/my_robot/tree/6422b6f069e86c0125b67d6358e99c36fb731168), ветка `competition`, коммит `6422b6f069e86c0125b67d6358e99c36fb731168`. Эту ревизию использует CI полного круга.

## Сборка

Если каталог `src/my_robot` ещё отсутствует, из корня проекта выполни в Ubuntu.

```bash
mkdir -p src
git clone --branch competition https://github.com/virusapex/my_robot.git src/my_robot
git -C src/my_robot checkout --detach 6422b6f069e86c0125b67d6358e99c36fb731168
```

На машине Даниила зайди из WSL в существующий контейнер с ROS 2 Lyrical.

```bash
/opt/ros-course-docker/docker -H unix:///run/ros-course-docker.sock exec -it \
  --user 1000:1000 -e HOME=/work -e ROS_DOMAIN_ID=32 -e ROS2CLI_DISABLE_DAEMON=1 \
  -e GZ_PARTITION=autorace-demo-test -w /work/Robotics_project_ROStics ros-course-wsl-gpu bash
```

Для новой среды зависимости пакетов устанавливаются под root из корня workspace через `rosdep install --from-paths src --ignore-src --rosdistro lyrical --skip-keys ament_python -y`. Для запуска нужны Gazebo, `ros_gz_sim`, `ros_gz_bridge` и `xacro`. Для просмотра камеры нужен `rqt_image_view`, для записи PNG нужны `cv_bridge` и Pillow. В указанном контейнере эти зависимости уже есть. Собери и запусти.

```bash
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install
source install/setup.bash
ros2 launch robot_bringup autorace_2026.launch.py rviz:=false
```

Для локальной установки ROS 2 Jazzy с Gazebo Harmonic перед сборкой подключи `/opt/ros/jazzy/setup.bash`. Для запуска без окна передай `'gz_args:=-r -s --headless-rendering autorace_2026.sdf'`. Если Gazebo падает внутри EGL при установленной переменной `LIBGL_ALWAYS_SOFTWARE`, очисти её командой `unset LIBGL_ALWAYS_SOFTWARE` и повтори запуск.

## Контрольный заезд

После сборки и подключения `install/setup.bash` запусти заезд в новой папке под `log/`. Сценарий самостоятельно запускает Gazebo и контроллер, задаёт расстановку, переключает светофор и открывает шлагбаум.

```bash
python3 -u tools/run_trial.py --first left --occupied right --seed 23 \
  --real-time-factor 0.25 --output log/autorace-local
python3 tools/score_trial.py log/autorace-local
```

Первый ожидаемый статус контроллера — `WAIT_GREEN`, последний — `DONE`. Проверка по записанной телеметрии выводит очки по станциям и сохраняет `score.json`.

[Локальная проверка на Jazzy и калибровка датчиков](evidence/stage5/README.md)

## Работа в команде

Каждый участник и его агент начинают с [AGENTS.md](AGENTS.md), затем открывают [проверенные приёмы](AGENT_SKILLS.md) и [команды демонстрации](USEFULL_ACTIONS_AND_COMMAND.md).

- `src/` · командные ROS-пакеты. В `src/lane_controller/` код детектора, ROS-адаптер, тесты и описание интерфейса. `src/my_robot/` — локальный клон зависимости.
- `docs/project/` · план введения и направления команды.
- `evidence/stageN/` · входные кадры, диагностические PNG, результаты и команды повторения.
- `log/actions/` · журнал действий команды и агентов по [общему формату](log/README.md). При продолжении чужой задачи проверь последние записи и состояние ветки.

## Материалы проекта

- [Этап 1 на AutoRace 2026](evidence/stage1/autorace2026/README.md) · команды, результаты и новые кадры.
- [Этап 4](evidence/stage4/README.md) · сравнение P, PD, PI и PID, график и видео.
- [Этап 3](evidence/stage3/README.md) · базовый P-регулятор, контрольный заезд и останов.
- [Этап 2](evidence/stage2/README.md) · детектор полосы, маски, тесты и живой отказ.
- [Первый прогон на AutoRace 2025](evidence/stage1/README.md) · архив исходной проверки.
- [Вводный план](docs/project/autorace-intro-plan.md) · четыре этапа от проверки камеры до сравнения регуляторов.
- [План команды](docs/project/autorace-team-plan.md) · направления работы и контрольные точки курса.
- [Физический робот на реальной трассе](docs/real-track-platform.md) · характеристики, параметры Pixhawk, геометрия, знаки осей, особенности механики/лидара и перенос станций (27.12.2026). Код и инструкции: [`tools/real_robot/`](tools/real_robot/README.md), результаты: [`evidence/real-track/`](evidence/real-track/README.md).
