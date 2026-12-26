# Панель робота

На Orange Pi с ROS Lyrical, cv2 и собранным ~/ardu_ws скопировать эту папку в ~/rosticks-setup/monitor. В server.py указаны адрес NetBird робота 100.107.245.65 и разрешённый ноутбук 100.107.134.113. При смене адресов обновить проверку клиента, Host и адрес сервера. Не открывать порт в публичную сеть.

После подключения NetBird в сеансе orangepi проверить активные службы. Запускать только отсутствующие процессы, при свободном ttyS0 и отсутствии другого источника /scan.

```bash
systemctl --user is-active rosticks-scan rosticks-web
systemd-run --user --unit=rosticks-scan bash -c 'source /opt/ros/lyrical/setup.bash; source ~/ardu_ws/install/setup.bash; export ROS_DOMAIN_ID=23; exec ros2 launch sllidar_ros2 sllidar_c1_launch.py serial_port:=/dev/ttyS0 inverted:=false angle_compensate:=true'
systemd-run --user --unit=rosticks-web bash "$HOME/rosticks-setup/monitor/run.sh"
```

Службы временные. Открыть http://100.107.245.65:8765/ на ноутбуке. GET /state отдаёт JSON со свежими данными /scan (метры, вправо и вниз на экране), /ap/status, /ap/twist/filtered и /ap/cmd_vel в домене 23. Ось X лидара направлена вверх на экране. Скорость EKF является оценкой. GET /camera возвращает JPEG с /dev/video0, при прогреве возможен 503. Поставить на паузу во всех вкладках за 3 секунды до запуска другого потребителя камеры. Нет публикации команд ROS.

Журнал bench.jsonl рядом с сервером содержит массивы [Unix, monotonic, ключ, данные] по времени приёма в секундах. Для speed и cmd записаны м/с и рад/с, для status режим, armed и failsafe. Ротация до четырёх файлов по 8 МБ. Остановить монитор командой systemctl --user stop rosticks-web.

Отмечать задания вручную по шкале tools/score_trial.py, скачать score.json перед сбросом. Импорт читает points и пересчитывает сумму. Автоматическая оценка в симуляции требует наземной истины Gazebo, на стенде она отсутствует.
