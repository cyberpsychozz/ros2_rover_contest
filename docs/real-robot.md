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
  - преобразование `angular.z` (+CCW) в `yaw_rate` NED (+CW) через `ros_vw_to_ned_yaw_rate`, перевод `linear.x` в тягу (`thrust = clamp(v * thrust_per_ms, max_thrust)`, по умолчанию у узла `thrust_per_ms=3.5`, `max_thrust=0.60`; `lane.launch.py` задаёт значения стендового теста 25.12 и включает регулятор скорости `SpeedController`: толчок при старте и поправку по скорости из `/odom`) и отправка `SET_ATTITUDE_TARGET` (`type_mask=0x83`);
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

### Быстрый путь: одна команда с Mac

Все команды ниже вводятся в терминале Mac, в папке репозитория. `<робот>` — имя,
которое вы пишете после `ssh`, `<папка>` — папка репозитория на роботе относительно
домашней.

**Один раз** создайте `tools/robot.conf` (он в `.gitignore`, адреса в репозиторий не попадают):

```bash
printf 'ROBOT=%s\nROBOT_REPO=%s\n' '<робот>' '<папка>' > tools/robot.conf
```

**Поставить код на робота и подготовить к заезду.** Сначала сделайте commit и push:

```bash
tools/deploy.sh --practice   # поедет сразу после команды --go, светофор не ждёт
tools/deploy.sh --race       # зачётный заезд: ждёт зелёный
```

Режим выбирается всегда явно, значения по умолчанию нет. Скрипт никогда не включает
моторы. Он останавливается, ничего не меняя, если на Mac есть незакоммиченное или
неотправленное, если на роботе кто-то менял файлы или если управление сейчас включено.
Если новая версия не собирается, на робота возвращается прежний коммит, а работающие
программы не перезапускаются.

**Поехать.** Робот начнёт двигаться: освободите трассу, держите руку на кнопке безопасности.

```bash
ssh -t <робот> '<папка>/tools/start_robot.sh --go practice'   # или --go race
```

Команда проверяет, что робот запущен именно в этом режиме, и просит ввести `go`.
Пока она открыта, Enter останавливает робота. Если связь пропадёт, робот продолжит ехать.
Перед следующей попыткой повторите `--go`: после остановки Pixhawk стоит в `Hold`.

**Остановить всё или запустить заново без обновления кода:**

```bash
ssh <робот> '<папка>/tools/start_robot.sh --stop'
ssh <робот> '<папка>/tools/start_robot.sh --race'
```

`start_robot.sh` делит программы на две части. **База** (лидар, камера, MAVLink-мост)
запускается один раз и работает дальше. **Код движения** (`lane_follower`, просмотр,
запись) перезапускается каждый раз. База перезапускается сама, если изменился код моста,
`lane.launch.py`, блоки `/**` и `mavlink_bridge` в `settings.yaml` или аргументы `имя:=значение`; скрипт пишет об этом `RESTARTING BASE`.
Если датчик молчит, скрипт называет его в строке `MISSING`. Почините и добавьте
`--restart-base`.

**Записи.** Каждая попытка сама пишется в `~/runs/run_ГГГГММДД_ЧЧММСС/` на роботе: от
включения управления до двух секунд после выключения. В `meta.json` — коммит, ветка,
незакоммиченные изменения, режим и параметры работающих узлов. Старые записи не
удаляются; если места мало, скрипт предупреждает. Скопировать на Mac:

```bash
ssh <робот> ls runs
scp -r <робот>:runs/run_20261228_120000 ~/Desktop/
```

Запись без включения управления, например когда робота толкают руками (команда на
роботе, остановка — Ctrl-C):

```bash
source tools/robot-env.bash && python3 tools/record_run.py --now
```

**ROS-домен.** На роботе используется домен 69. Он задан в одном месте,
`tools/robot-env.bash`. Для ручных команд `ros2` выполняйте в каждом терминале робота:

```bash
source tools/robot-env.bash
```

### Настройки

Все настраиваемые числа реального робота — в одном файле
[`settings.yaml`](../src/rover_contest/config/settings.yaml), с пояснением у каждого.

- Изменить насовсем: поправить файл и снова запустить `tools/start_robot.sh`. Сборка не нужна.
- Только на один запуск: `tools/start_robot.sh --practice max_linear:=0.25 kp:=1.2`.
  Опечатка в имени — ошибка, а не тихий пропуск.
- Второй набор: скопировать файл и запустить с `settings:=/путь/к/копии.yaml`.
- Какие значения были в заезде: `params` в `meta.json` этой записи.

Отдельно лежат только цвета разметки (`lane_thresholds.yaml`, их пишет `tune_lane.py`) и
измеренные размеры робота и камеры (`rover_contest/geometry.py`). Тест `test_settings.py`
проверяет, что программы читают каждое имя из файла и что ни одно не забыто.

### Заезд по разметке с чекпоинтами

`checkpoints.launch.py` запускает один `lane_follower`, камеру и MAVLink-мост.
Обычно его запускает `start_robot.sh`; ниже — ручной запуск. Отдельно запустите
лидар с топиком `/scan`. Для этого режима нужна свежая
одометрия Pixhawk в `/odom`. Запускайте из корня собранного workspace:

```bash
source tools/robot-env.bash
colcon build --symlink-install --packages-select rover_contest
source install/setup.bash
ros2 launch rover_contest checkpoints.launch.py detector_config:="$PWD/lane_thresholds.yaml"
```

Для старта используйте те же сервисы `set_guided`, `check_ready` и
`enable_control`, что описаны ниже. Сервис `/race/start` относится только к
сценарию по карте.

#### Старт и отсчёт пути

1. После загрузки поставьте робот на линию старта/финиша. Pixhawk уже
   публикует `/odom`, но сценарий его пока не использует, поэтому робот можно
   свободно переносить.
2. Команда «старт» — это `/robocar/enable_control` с `data: true`. По ней
   `lane_follower` вызывает `course.reset()`: этап, счётчик блоков и пройденный
   путь обнуляются, прошлая позиция забывается. Робот стоит в этапе
   `wait_green` и ждёт зелёный. `/odom` в это время не используется: дрейф,
   скачки и перенос робота ни на что не влияют.
3. Зелёный на трёх новых кадрах подряд — робот трогается. Позиция в этот момент
   становится началом отсчёта. Дальше путь
   (`odom_distance_m`) складывается из перемещений вдоль курса робота; движение
   назад вычитается. Сам `/odom` не обнуляется, его числа могут быть любыми.

Интервалы поиска парковки и шлагбаума и расстояние до финиша считаются от начала
своего этапа, а не от старта.

Для повторной попытки выключите управление, верните робот на старт и включите
снова. Между выключением и включением подождите около секунды: `lane_follower`
узнаёт о них из `/mavlink/status`, который приходит раз в 0,5 с, и слишком
быстрое переключение может пропустить. Тогда путь не обнулится.

На роботе нет GPS. Колёсные энкодеры работают: `WRC_ENABLE=0` выключает только
регулятор скорости колёс, а в оценку положения энкодеры входят. Но курс дрейфует
даже в покое (около 0,45°/с), а путь в `/odom` завышен: 0,90 м прошли, 1,217 м показано
(один замер 25.12.2026). Обнуление на старте убирает только то, что накопилось до него. Скачки
позиции не проверяются: дрейф и скачки во время заезда попадают в пройденный
путь и в положение на парковке. Перед заездом сравните `odom_distance_m` с
расстоянием, измеренным рулеткой.

#### Светофор

Детектор (`traffic_light.py`) ищет на кадре яркое насыщенное зелёное пятно
размером с лампу, центр которого лежит в заданной области. Координаты полигона
и одометрия ему не нужны. Один и тот же кадр считается один раз; кадр без
зелёного или устаревшие датчики сбрасывают счёт. По таймауту робот не стартует.
Остановка в жёлтой зоне до старта выключена (`brake_state: waiting`) и
взводится, когда робот трогается.

> [!WARNING]
> Пороги подобраны по кадрам двух заездов с настоящим светофором: зелёный и
> красный проверены, жёлтый — нет. Детектор смотрит только в левую половину
> кадра, где светофор стоял в обоих заездах. Если его переставят направо,
> поставьте `light_x_max: 640` в `settings.yaml`.

**Ручной старт**, если зелёный горит, а робот стоит. Работает только в этапе
`wait_green` при включённом управлении и свежих датчиках:

```bash
ros2 service call /checkpoints/go std_srvs/srv/Trigger {}
```

**Без светофора**: робот поедет сразу после `enable_control`.

```bash
ros2 launch rover_contest checkpoints.launch.py detector_config:="$PWD/lane_thresholds.yaml" wait_for_green:=false
```

**Почему не едет** — поля `ros2 topic echo /lane/status`. `light` работает и до
включения управления, поэтому светофор можно проверить заранее.

| `light` | Что значит |
|---|---|
| `green` | лампа найдена; `green_frames` растёт до 3 |
| `no_green` | подходящего цвета нет: горит другой сигнал или не подходят `light_h_*`, `light_s_min`, `light_v_min` |
| `too_small`, `too_big` | цвет подходит, размер нет: `light_blob_min_px`, `light_blob_max_px` |
| `outside_region` | пятно нужного размера вне области `light_x_*`, `light_y_*` |
| `off` | светофор уже не нужен, робот стартовал |

`light_blob` — центр и площадь этого пятна: `[x, y, пиксели]` для кадра 640×480.

**Кадры для настройки.** Робот на линии старта, камера запущена. Команда только
читает камеру. Светофор переключается сам, поэтому снимайте цикл целиком:
запустите команду и сразу нажмите переключение на пульте.

```bash
python3 tools/save_frames.py cycle --count 200 --every 0.2 --timeout 60
```

Кадры попадут в `~/light_frames`, по цветам их разбирают потом.

#### Что происходит на трассе

- После зелёного ровер едет по разметке. После тормозной остановки включает объезд
  блоков. Лежачие полицейские проходят на ведении по линии без отдельного
  распознавания.
- Объезд блока (`block_gap.py`): камера даёт положение полосы, лидар — блок.
  Полоса минус блок — это два проезда, слева и справа, и робот едет в тот, куда
  помещается. Если блок закрывает разметку, полоса берётся из памяти: последнее
  измеренное положение плюс пройденный с тех пор путь (по гироскопу, не дальше
  0,7 м). Если несколько кадров подряд показывают другую полосу, она заменяет
  запомненную.
- Возле блоков скорость снижается до `avoid_speed_cap`. Если проезда нет, робот
  останавливается, немного отъезжает назад и смотрит снова, не больше шести раз
  подряд. На месте он не разворачивается. Защита линии действует и при объезде.
- Блок считается, если его видели между линиями минимум на трёх сканах и его
  проехала **задняя** часть робота.
- Пока робот ждёт на старте, он измеряет по кадрам, где горизонт камеры
  (`horizon` в `/lane/status`): от наклона камеры зависят все расстояния.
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
[`settings.yaml`](../src/rover_contest/config/settings.yaml).
Начальные значения нужно сверить на полигоне. Свою копию можно передать
через `settings:=/путь/к/файлу.yaml`. Прекратить движение можно через
`/robocar/set_hold`.

#### Этапы и причины остановки

Состояние показывает `ros2 topic echo /lane/status`: этап — `checkpoint`,
ошибка — `checkpoint_fault`, блоки — `blocks_passed`, путь от старта —
`odom_distance_m`, доля синего — `parking_blue_fraction`, выбранная клетка —
`parking_bay` (`0` — ближняя, `1` — дальняя).

| Этап (`checkpoint`) | Когда переходит дальше | Ошибка (`checkpoint_fault`) |
|---|---|---|
| `wait_green` | зелёный на `green_frames` новых кадрах подряд или `/checkpoints/go` | — (ждёт без ограничения времени) |
| `start_and_brake` | закончилась тормозная остановка | — |
| `blocks` | пройдено три блока | `three_blocks_unconfirmed`: не успел за `blocks_timeout_s` |
| `seek_parking` | синий чекпоинт на трёх кадрах подряд | `parking_checkpoint_unconfirmed`: проехал `parking_search_limit_m` |
| `parking_*` | заехал, постоял, выехал и повернулся вдоль дороги | `parking_timeout`: не успел за `parking_timeout_s` |
| `gate_approach` | закрытый шлагбаум на трёх сканах подряд, робот стоит | `closed_gate_unconfirmed`: проехал `gate_search_limit_m` |
| `gate_wait` | свободный коридор на пяти сканах подряд | `gate_open_unconfirmed`: не дождался за `gate_wait_timeout_s` |
| `finish` | проехал `finish_distance_m` | — |
| `done` | заезд окончен, робот стоит | — |

При любой ошибке этап становится `fault`, и робот стоит до нового старта.

Поле `reason` объясняет остановку без ошибки сценария: `waiting_for_control` —
управление выключено или нет свежего `/mavlink/status`;
`waiting_for_fresh_sensors` — устарели камера или лидар;
`waiting_for_checkpoint_odom` — `/odom` старше 0,5 с,
`waiting_for_checkpoint_scan` — в скане меньше трёх точек (в этапах
`start_and_brake` и `blocks` робот едет и без них); `lane_lost` — не видно разметки; `obstacle` и
`parking_path_blocked` — путь перекрыт; `no_gap` — рядом с блоком нет проезда,
куда помещается робот. `passing_block` и `backing_off` — не остановка: робот
проезжает мимо блока или отъезжает назад. Когда причина исчезает, робот
продолжает с того же этапа, если управление не выключалось.

### Запуск сценария по карте

На роботе должен быть предварительно запущен узел лидара, публикующий `/scan` (например, `sllidar_ros2`), и собран workspace:

```bash
source tools/robot-env.bash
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
