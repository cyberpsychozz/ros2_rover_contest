# AGENTS.md

Руководство для разработчиков и ИИ-агентов, работающих параллельно над `ros2_rover_contest`.

## 1. Назначение и архитектура

Репозиторий разделён на два независимых контура. Меняя один, не ломайте другой:

- **Симулятор Gazebo (`use_sim_time:=true`)** — должен оставаться работоспособным с дефолтными параметрами:
  - `src/rover_contest/launch/race.launch.py`, `launch/simulation.launch.py`
  - `src/rover_contest/rover_contest/race_node.py`
  - `src/rover_contest/rover_contest/mission.py`
  - `src/rover_contest/rover_contest/track.py`
  - `src/rover_contest/rover_contest/perception.py`
  - `src/rover_contest/config/track.yaml`
  - `tools/trial.py`, `tools/trial.sh`, `tools/sim-env.bash`, `tools/fetch-simulator.sh`
- **Реальный робот (`Orange Pi` + `Pixhawk` + `USB-камера` + `SLLIDAR C1`)**:
  - `src/rover_contest/launch/lane.launch.py` — ведение по полосе (камера + лидар + MAVLink-мост)
  - `src/rover_contest/launch/checkpoints.launch.py` — `lane.launch.py` с включённым сценарием чекпоинтов (`checkpoints: true`, `config/checkpoints.yaml`)
  - `src/rover_contest/launch/real.launch.py` — запуск `race_node` на реальном роботе (`allow_real_time: true`)
  - `src/rover_contest/rover_contest/mavlink_bridge.py` — собственный мост MAVLink v2 ↔ ROS 2 без внешних зависимостей
  - `src/rover_contest/rover_contest/lane_follower.py` — детектор лент, PID, стоп в жёлтой зоне, объезд блоков, опциональный запуск `CheckpointCourse`
  - `src/rover_contest/rover_contest/checkpoint_course.py` — автомат чекпоинтов (зелёный светофор → 3 блока → синяя парковка → шлагбаум → финиш)
  - `src/rover_contest/rover_contest/traffic_light.py` — поиск зелёной лампы на кадре для старта `CheckpointCourse`
  - `src/rover_contest/config/checkpoints.yaml` — расстояния и геометрия чекпоинтов, пороги светофора
  - `lane_thresholds.yaml` — откалиброванные пороги детектора под реальную трассу
  - `tools/tune_lane.py`, `tools/auto_tune_lane.py`, `tools/live_view.py`, `tools/save_frames.py` — настройка порогов, просмотр камеры/лидара и сохранение кадров
  - `datasets/hand_walk/` — записанный полный круг по реальной трассе (`hand_walk.mp4`, `hand_walk.tgz`)

Подробная документация: `docs/real-robot.md`, `docs/lane-tuning.md`, `docs/simulation.md`, `docs/architecture.md`, `docs/results.md`.

## 2. Правила параллельной работы и Git

- **Перед началом любой задачи** синхронизируйтесь и проверьте свежие коммиты коллег:
  ```bash
  git fetch --all --prune
  git status --short
  git log --all --oneline --decorate -n 15
  ```
- **Ветки**:
  - рабочая ветка для реального робота — `real-robot-support`;
  - в `main` напрямую без согласования не пушить;
  - крупные или экспериментальные задачи делайте в отдельной ветке.
- **Перед `git push`** выполните `git pull --rebase origin real-robot-support` (или `merge`, если требуется) и перепроверьте тесты.
- **Общие файлы с высоким риском конфликтов**:
  - `src/rover_contest/rover_contest/lane_follower.py`
  - `src/rover_contest/launch/lane.launch.py`
  - `lane_thresholds.yaml`
  - `docs/real-robot.md`
  Не перезаписывайте их целиком и не откатывайте чужие правки — делайте точечные изменения и согласуйте интерфейс параметров/топиков.
- **Изоляция новых фич**: новые этапы и режимы выносите в отдельные модули с флагом включения и безопасными значениями по умолчанию (по образцу `checkpoint_course.py` и `checkpoints: true` в `checkpoints.launch.py`), чтобы базовые `lane.launch.py` и `race.launch.py` продолжали работать как раньше.
- **Коммиты**: не коммитьте артефакты сборки и кэш (`build/`, `install/`, `log/`, `runs/`, `__pycache__/`, `.pytest_cache/`) и временные файлы.

## 3. Инварианты железа и безопасности (`Orange Pi` + `Pixhawk`)

- **Pixhawk**:
  - не перепрошивайте Pixhawk и не меняйте его параметры без явного запроса пользователя;
  - транспорт — MAVLink v2 по UART `/dev/ttyS3 @ 57600`;
  - управление в режиме `Guided` (`15`) работает через `SET_ATTITUDE_TARGET` (`msgid=82`, `type_mask=0x83`: `body_yaw_rate` и `thrust`), а `SET_POSITION_TARGET_LOCAL_NED` игнорируется;
  - `mavlink_bridge` ждёт постоянную публикацию `/cmd_vel` (включая `(0.0, 0.0)` при удержании/остановке, `stop_on_zero=False`, `cmd_timeout_s=0.50` со сбросом в `Hold=4` при потере команд).
- **Безопасность приводов**:
  - никогда не включайте `/robocar/enable_control {data: true}` без явного подтверждения пользователя;
  - проверка готовности: `/robocar/set_guided` → `/robocar/check_ready`;
  - быстрая остановка: `/robocar/set_hold` (или `/robocar/enable_control {data: false}`).
- **Лидар (`SLLIDAR C1`, `/dev/ttyS0 @ 460800`, `frame_id:=laser_frame`)**:
  - установлен в задней части шасси (`x = -0.130 м` в `base_link`, ~`0.23 м` до переднего бампера);
  - для реального робота используйте `is_stop_blocked()` в `lane_follower.py` (сейчас `stop_dist_m=0.24`, `stop_half_width_m=0.125`), а не симуляторный `perception.blocked()` (его запас слишком мал для реального выбега и задержек).
- **Одометрия `/odom` из Pixhawk**:
  - на текущей сборке нет GPS и отключены колёсные энкодеры (`WRC_ENABLE=0`), поэтому `LOCAL_POSITION_NED` заметно дрейфует по позиции и курсу даже в покое;
  - при работе с `checkpoint_course.py` и `config/checkpoints.yaml` учитывайте этот дрейф и всегда сверяйте интервалы поиска и дистанции на реальной трассе (не полагайтесь на `/odom` для слепого ведения по полосе).
- **Камера и трасса**:
  - разрешение `640×480` (`v4l2_camera_node` на `/dev/video0`); модель ширины полосы `width(y) = 7.131 * (y - 245.4)` подогнана по `hand_walk` — при смене угла/высоты камеры её нужно пересчитать (`tools/auto_tune_lane.py`);
  - на реальной трассе есть бирюзово-зелёная зона разгона/торможения, горизонтальные жёлтые полосы торможения, коричневые неровности (попадающие в жёлтую маску) и сильные блики от потолочных ламп;
  - однократная остановка в жёлтой зоне (`detect_brake_zone`) должна быть привязана к `enabled == True` из `/mavlink/status`, а при ожидании светофора — к выходу из `wait_green`, чтобы не расходоваться до старта.

## 4. Проверки перед коммитом

Все команды запускаются из корня `ros2_rover_contest`. **Сохраняйте существующий `PYTHONPATH`** при запуске `pytest` (иначе ROS-пакеты вроде `geometry_msgs` не найдутся).

- Локально (например, ROS 2 Jazzy):
  ```bash
  source /opt/ros/jazzy/setup.bash
  python3 -m py_compile \
    src/rover_contest/rover_contest/*.py \
    src/rover_contest/launch/*.py \
    tools/tune_lane.py tools/auto_tune_lane.py tools/live_view.py
  PYTHONPATH="src/rover_contest:$PYTHONPATH" pytest -v src/rover_contest/test
  ```
- На роботе (ROS 2 Lyrical, `ROS_DOMAIN_ID=23`):
  ```bash
  source /opt/ros/lyrical/setup.bash
  export ROS_DOMAIN_ID=23
  colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF
  PYTHONPATH="src/rover_contest:$PYTHONPATH" pytest -v src/rover_contest/test
  ```
- Если меняете `LaneDetector`, пороги или `lane_thresholds.yaml`, обязательно проверьте результат офлайн на `datasets/hand_walk/` (из `hand_walk.tgz` / `hand_walk.mp4`).

## 5. Работа с роботом (`ssh Orange`)

- Не подключайтесь к `Orange`, если пользователь не просил или явно указал, что робот сейчас недоступен/далеко.
- Для фонового запуска процессов по SSH используйте `setsid -f ... >/tmp/<name>.log 2>&1 </dev/null`, чтобы сессия не зависала.
- Избегайте `pkill -f` с паттерном, который встречается в самой строке SSH-команды (иначе `pkill` убьёт собственную `bash -c`-сессию). Используйте `killall -9 <exec>` или отбор PID через `ps ... | awk ...`.
