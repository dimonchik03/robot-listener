# robot-listener

Магістерська дисертація: **«Методи завадостійкої голосової взаємодії з мобільним роботом-кур'єром для захищеного підвезення ліків людям з обмеженою мобільністю»**.

Гусенична платформа (35×15×25 см) · Raspberry Pi 5 · YDLidar X3 · ReSpeaker XVF3800 · ROS 2 Jazzy · Gazebo Harmonic. Методологія sim-first: усе спочатку в симуляції, потім на залізо.

Документація: [docs/](docs/) — дослідження теми, план реалізації, демо-план, e2e-тест, ринкове дослідження.

## Симуляція (Docker)

Вимоги: Docker Desktop. Працює на Apple Silicon (arm64) і x86_64; GPU не потрібен (headless-рендеринг сенсорів через Mesa).

```bash
make image     # зібрати образ (ROS 2 Jazzy + Gazebo Harmonic + Nav2 + slam_toolbox)
make ws        # зібрати ROS 2 workspace (colcon)
make sim       # запустити headless-симуляцію
```

Візуалізація з хоста: встановіть [Foxglove Studio](https://foxglove.dev/download), підключіться до `ws://localhost:8765` (панелі: Map/TF/LaserScan).

У других терміналах:

```bash
make slam      # SLAM (slam_toolbox, будує карту)
make teleop    # керування стрілками (↑↓←→ або WASD, пробіл — стоп, q — вихід)
make nav       # Nav2 (RPP-контролер)
make map-save  # зберегти карту в ./maps/
```

Разова навігаційна ціль без Foxglove:

```bash
docker compose exec sim ros2 action send_goal /navigate_to_pose nav2_msgs/action/NavigateToPose "{pose: {header: {frame_id: map}, pose: {position: {x: 2.2, y: -1.5}, orientation: {w: 1.0}}}}"
```

## Структура

```
docker/              Dockerfile + entrypoint
docker-compose.yml   сервіс sim (порт 8765 — Foxglove)
ros2_ws/src/
  medbot_description  URDF/xacro робота (diff-drive наближення гусениць, лідар @0.22 м, IMU, mic_array_frame)
  medbot_sim          світ apartment.sdf, sim.launch.py, ros_gz міст
  medbot_bringup      slam.launch.py / nav.launch.py + конфіги (slam_toolbox, Nav2 RPP)
docs/                дослідження і плани
```

## Дорожня карта

- [x] Скаффолд симуляції: світ, робот, SLAM, Nav2
- [ ] Голосовий стек: інтенти через `/voice_text` (сим), пізніше XVF3800 + faster-whisper
- [ ] Іменовані локації + FSM кур'єра + відсік із серво-кришкою
- [ ] Mock-DoA «до мене» → заземлення на лідарні кластери
- [ ] Перенесення на залізо (rf2o + IMU EKF замість одометрії плагіна)
