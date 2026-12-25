# Запуск на реальном роботе

Адаптация контроллера `rover_contest` для работы на реальной машинке (`Orange Pi` + `ArduPilot Rover` на `Pixhawk` + `USB-камера` + `SLLIDAR`) без перепрошивки или перенастройки Pixhawk и без поломки запуска в симуляторе Gazebo (`race.launch.py`).

## Зачем нужны эти изменения

Исходная версия `rover_contest` создавалась под симулятор Gazebo и опиралась на предположения, которые не выполнялись на реальном железе:

1. **Время симуляции**: `RaceNode` падал при `use_sim_time:=false` (`allow_real_time` отсутствовал).
2. **Транспорт Pixhawk**: контроллер на роботе работает по `MAVLink v2` на `/dev/ttyS3` (`57600` бод), а не по `XRCE-DDS` (`/ap/*`). Чтобы не перепрошивать Pixhawk и не тянуть `mavros`/`pymavlink`, нужен лёгкий мост `MAVLink v2 <-> ROS 2`.
3. **Команда движения в `Guided` (`mode=15`)**: на данной прошивке ArduPilot Rover пакеты `SET_POSITION_TARGET_LOCAL_NED` игнорируются, а `MAV_CMD_NAV_SET_YAW_SPEED` отклоняется (`ACK result=3`). Реально моторы управляются в `Guided=15` через `SET_ATTITUDE_TARGET` (`msgid=82`, `type_mask=0x83`: задание `body_yaw_rate` и `thrust`).
4. **Одометрия и курс**: без `XRCE-DDS` на роботе нет отдельного топика `/imu` и готового `/odom`, но Pixhawk шлёт `ATTITUDE` и `LOCAL_POSITION_NED`, из которых можно формировать `/odom` и `TF` `odom -> base_footprint`.
5. **USB-камера без калибровки и с задержками на CPU**: `v4l2_camera_node` без файла калибровки не публикует валидную матрицу `K` в `/camera/camera_info`, а программная конвертация `yuy2 -> rgb8` на Orange Pi периодически даёт джиттер кадра больше `0.40` с (приводило к ложному `waiting_for_fresh_sensors`).
6. **Остановки и сценарий `race`**:
   - при `publish_zero_when_idle: False` во время остановки перед препятствием (`blocked()`) `rover_race` публиковал `(0.0, 0.0)` один раз и замолкал, из-за чего `mavlink_bridge` отключался по `cmd_vel timeout`;
   - при `stop_on_zero: True` любая нулевая команда `(0.0, 0.0)` переводила `mavlink_bridge` в `Hold` и блокировала дальнейший проезд;
   - в режиме `race` миссия бесконечно ждала 3 кадра зелёного светофора в координатах полигона Gazebo `(-0.6054, -1.3215, 0.128)`.

## Что именно и как изменено

### 1. Мост MAVLink v2: `src/rover_contest/rover_contest/mavlink_bridge.py`

Узел `MavlinkBridgeNode` (`console_scripts`: `mavlink_bridge`) связывает `/dev/ttyS3 @ 57600` с ROS 2:

- **Собственный кодек MAVLink v2 без внешних зависимостей**:
  - X.25 CRC-16/MCRF4XX (`mavlink_crc`), упаковка со стандартным усечением хвостовых нулей (`encode_frame`), потоковый разбор (`decode_frames`), работа с POSIX UART без блокировок (`SerialPort`).
- **Телеметрия -> ROS 2**:
  - разбор `HEARTBEAT` (состояние `armed`, текущий `mode`), `ATTITUDE` (`yaw`, `yawspeed`), `LOCAL_POSITION_NED` (`x`, `y`, `vx`, `vy`), `SERVO_OUTPUT_RAW`;
  - пересчёт `NED -> локальный планарный ROS ENU` относительно позы старта (`ned_to_ros_planar`, `ned_vel_to_body_vw`) с публикацией `nav_msgs/Odometry` в `/odom` и трансформы `odom -> base_footprint` в `/tf`;
  - запрос потоков `ATTITUDE` и `LOCAL_POSITION_NED` с частотой `stream_hz` (по умолчанию `20.0` Гц) и периодический GCS `HEARTBEAT` (1 Гц);
  - диагностический JSON в `/mavlink/status` (`hb_ok`, `armed`, `mode`, `odom_ok`, `yaw_deg`, `servo`, `enabled`, `problems`).
- **ROS 2 `/cmd_vel` -> Pixhawk**:
  - подписка на `geometry_msgs/TwistStamped` в `/cmd_vel` (допускаются `frame_id` `base_link`, `base_footprint` или пустой);
  - преобразование `angular.z` (+CCW) в `yaw_rate` NED (+CW) через `ros_vw_to_ned_yaw_rate`, перевод `linear.x` в тягу (`thrust = clamp(v * thrust_per_ms, max_thrust)`, по умолчанию `thrust_per_ms=3.5`, `max_thrust=0.60`) и отправка `SET_ATTITUDE_TARGET` (`type_mask=0x83`);
  - при `stop_on_zero=False` (значение по умолчанию) команда `(0.0, 0.0)` удерживает робота на месте нулевой тягой, не сбрасывая разрешение на движение.
- **Сервисы безопасности и watchdog**:
  - `/robocar/check_ready` (`std_srvs/srv/Trigger`) — проверяет `HEARTBEAT`, `armed`, `Guided=15`, свежесть `/odom` и `/scan`;
  - `/robocar/set_guided` (`std_srvs/srv/Trigger`) — переводит Pixhawk в `GUIDED` (`15`);
  - `/robocar/set_hold` (`std_srvs/srv/Trigger`) — отключает управление и переводит в `HOLD` (`4`);
  - `/robocar/enable_control` (`std_srvs/srv/SetBool`) — включает или выключает передачу `/cmd_vel` на моторы;
  - при потере свежего `/cmd_vel` дольше `cmd_timeout_s` (`0.50` с), выходе из `Armed+Guided`, некорректном `frame_id`, `NaN/Inf` или выключении узла подаёт `(0.0, 0.0)` и переводит Pixhawk в `HOLD` (`4`).

### 2. Параметры и старт миссии: `mission.py` и `race_node.py`

Все значения по умолчанию сохранены прежними, чтобы симуляция (`race.launch.py`) работала без изменений:

- **`src/rover_contest/rover_contest/mission.py`**:
  - в `Mission.__init__` добавлен флаг `wait_for_green=True` и признак ручного старта `manual_start=False`;
  - добавлен метод `start_now()`;
  - в `wait_start` переход к `to_brake` происходит при `mode == 'lane'`, `not self.wait_for_green`, `self.manual_start` или `self.signal_frames >= 3`.
- **`src/rover_contest/rover_contest/race_node.py`**:
  - добавлены ROS-параметры:
    - `allow_real_time` (`False`) — разрешает работу с `use_sim_time:=false`;
    - `use_odom_yaw` (`False`) — брать курс `yaw` из `/odom` вместо отдельного `/imu`;
    - `cmd_frame_id` (`'base_footprint'`), `min_linear` (`-0.23`), `max_linear` (`0.37`), `max_angular` (`1.20`);
    - `fallback_hfov_deg` (`0.0`) — вычисляет приближённые параметры камеры `fx, fy, cx, cy` по размеру кадра при отсутствии `/camera/camera_info`;
    - `max_sensor_age_s` (`0.40`) — допустимый возраст сообщений сенсоров;
    - `publish_zero_when_idle` (`True`) — публиковать ли `(0.0, 0.0)` при простое/остановке перед препятствием;
    - `wait_for_green` (`True`) — ждать ли зелёный сигнал светофора в режиме `race`;
  - добавлен сервис `/race/start` (`std_srvs/srv/Trigger`) для ручного запуска гонки;
  - сброс часов `clock_reset` отслеживается только при `use_sim_time == True`.

### 3. Профиль запуска и сборка: `real.launch.py`, `setup.py`, `package.xml`

- **`src/rover_contest/launch/real.launch.py`**:
  - поднимает `mavlink_bridge`, `v4l2_camera_node` (`640x480` -> `/camera/image_raw`, `/camera/camera_info`) и `rover_race`;
  - аргументы запуска: `mode` (`lane`/`race`, по умолчанию `lane`), `wait_for_green` (`false`), `launch_mavlink` (`true`), `serial_port` (`/dev/ttyS3`), `baudrate` (`57600`), `launch_camera` (`true`), `video_device` (`/dev/video0`), `max_linear` (`0.10`), `max_angular` (`0.30`);
  - для реального робота передаёт: `use_sim_time: False`, `allow_real_time: True`, `use_odom_yaw: True`, `cmd_frame_id: 'base_link'`, `fallback_hfov_deg: 115.0`, `max_sensor_age_s: 1.5`, `publish_zero_when_idle: True`, `stop_on_zero: False`.
- **`src/rover_contest/setup.py`**: зарегистрирован entry point `mavlink_bridge = rover_contest.mavlink_bridge:main`.
- **`src/rover_contest/package.xml`**: добавлена зависимость исполнения `tf2_ros`.

### 4. Тесты: `test_mavlink_bridge.py` и `test_mission.py`

- **`src/rover_contest/test/test_mavlink_bridge.py`**: проверка декодирования реального `HEARTBEAT` с Pixhawk, roundtrip-тесты `SET_POSITION_TARGET_LOCAL_NED` и `SET_ATTITUDE_TARGET`, проверка знаков и поворота координат `NED <-> ROS`.
- **`src/rover_contest/test/test_mission.py`**: добавлен `test_race_starts_without_green_when_disabled_or_manual_start` для `wait_for_green=False` и вызова `start_now()`.

## Как запускать на реальном роботе

### Заезд по разметке с чекпоинтами

`checkpoints.launch.py` запускает один `lane_follower`, камеру и MAVLink-мост.
Отдельно запустите лидар с топиком `/scan`. Для этого режима нужна свежая
одометрия Pixhawk в `/odom`. Запускайте из корня собранного workspace:

```bash
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --packages-select rover_contest
source install/setup.bash
ros2 launch rover_contest checkpoints.launch.py detector_config:="$PWD/lane_thresholds.yaml"
```

Для старта используйте те же сервисы `set_guided`, `check_ready` и
`enable_control`, что описаны ниже. Каждое включение управления начинает
сценарий заново, поэтому перед повторной попыткой верните робот на старт.
Максимальная команда скорости по умолчанию — 0,10 м/с.

- На старте ровер едет по разметке. После тормозной остановки включает объезд
  блоков. Лежачие полицейские проходят на ведении по линии без отдельного
  распознавания.
- Блок подтверждается тремя отдельными сканами лидара. Его положение
  запоминается в локальной системе одометрии. Счётчик увеличивается после
  проезда за запомненную точку с запасом. Минимальный интервал между
  позициями защищает от повторного счёта одного блока.
- После третьего блока ровер проверяет синее покрытие в заданном интервале
  пути. У синего чекпоинта он останавливается и ищет лидаром занятую клетку
  среди двух ожидаемых. При уверенной асимметрии выбирает свободную,
  заезжает, ждёт и выезжает задним ходом. Знак парковки не используется.
- После парковки ровер ищет шлагбаум в заданном интервале пути. Он должен
  сначала увидеть закрытый шлагбаум, а затем подтвердить свободный коридор
  по нескольким сканам с возвратами дальше перекладины. Проверьте, что
  закрытая перекладина попадает в плоскость лидара, а за открытой есть
  отражения в коридоре. Уже открытый при подъезде шлагбаум этим способом
  не подтверждается.
- После открытия ровер следует по линии заданное расстояние и останавливается.
  Финишный створ камерой не распознаётся.

Геометрия клеток, интервалы поиска и расстояние до финиша задаются в
[`checkpoints.yaml`](../src/rover_contest/config/checkpoints.yaml).
Начальные значения нужно сверить на полигоне. Свою копию можно передать
через `checkpoint_config:=/путь/к/файлу.yaml`. Текущий этап, счётчик блоков
и причину остановки показывает `ros2 topic echo /lane/status`. Прекратить
движение можно через `/robocar/set_hold`.

### Запуск сценария по карте

На роботе должен быть предварительно запущен узел лидара, публикующий `/scan` (например, `sllidar_ros2`), и собран workspace:

```bash
source /opt/ros/lyrical/setup.bash
colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF
source install/setup.bash
```

1. **Запуск контроллера** (режим движения по полосе с остановкой перед препятствиями):

```bash
ros2 launch rover_contest real.launch.py mode:=lane
```

Для запуска сценария гонки без ожидания светофора:

```bash
ros2 launch rover_contest real.launch.py mode:=race
```

Если нужен ручной старт или ожидание светофора в `race`:

```bash
ros2 launch rover_contest real.launch.py mode:=race wait_for_green:=true
# после проверки готовности:
ros2 service call /race/start std_srvs/srv/Trigger {}
```

2. **Проверка и включение приводов** (во втором терминале после армирования Pixhawk):

```bash
ros2 service call /robocar/set_guided std_srvs/srv/Trigger {}
ros2 service call /robocar/check_ready std_srvs/srv/Trigger {}
ros2 service call /robocar/enable_control std_srvs/srv/SetBool "{data: true}"
```

3. **Остановка и диагностика**:

```bash
ros2 service call /robocar/enable_control std_srvs/srv/SetBool "{data: false}"
# или аварийный останов:
ros2 service call /robocar/set_hold std_srvs/srv/Trigger {}
ros2 topic echo /mavlink/status
ros2 topic echo /race/status
```

> [!NOTE]
> В режиме `race` траектория и станции (`brake_hold`, `roadwork`, `find_parking`, `wait_gate`) привязаны к координатам трассы из `config/track.yaml` и позе старта `spawn`, поэтому для полного автономного круга реальный полигон, стартовая поза и калибровка камеры должны им соответствовать.
