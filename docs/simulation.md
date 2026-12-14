# Симуляция AutoRace 2026

Рабочая связка — Ubuntu 26.04, ROS 2 Lyrical и Gazebo Jetty. Берём
[официальный симулятор](https://github.com/virusapex/my_robot/tree/6422b6f069e86c0125b67d6358e99c36fb731168)
из ветки `competition`. Команды выполняются из корня проекта.

## Один раз

Если `gz sim --versions` или `ros2 pkg prefix ros_gz_sim` не находят
Gazebo после подключения ROS, установи системный пакет:

```bash
sudo apt install ros-lyrical-ros-gz
```

Сборка:

```bash
source /opt/ros/lyrical/setup.bash
bash tools/fetch-simulator.sh
rosdep install --from-paths src --ignore-src --rosdistro lyrical -r -y
colcon build --symlink-install --cmake-args -DBUILD_TESTING=OFF
```

## Полный заезд одной командой

```bash
bash tools/trial.sh --first right --occupied left
```

Команда запускает Gazebo без окон, проводит заезд и сохраняет журнал в `runs/`.
Для просмотра трассы с окнами используй последовательность ниже. Если
на домене уже есть ROS-узлы, задай свободный `ROVER_SIM_DOMAIN` во всех терминалах.

## Терминал 1 · трасса

```bash
source tools/sim-env.bash
ros2 launch robot_bringup autorace_2026.launch.py
```

Для прогона без окон вместо последней команды:

```bash
ros2 launch robot_bringup autorace_2026.launch.py rviz:=false \
  gz_args:='-r -s --headless-rendering autorace_2026.sdf'
```

## Терминал 2 · движение

```bash
source tools/sim-env.bash
ros2 launch rover_contest race.launch.py
```

Для отдельной проверки траектории, поворотов и неровностей:

```bash
ros2 launch rover_contest race.launch.py mode:=lane
```

В этом режиме робот начинает движение после появления датчиков и завершает
его перед стройкой.
Перед каждым новым прогоном перезапусти симулятор и контроллер.

## Терминал 3 · судья и запись результатов

```bash
source tools/sim-env.bash
python3 tools/trial.py --first right --occupied left --seed 41 \
  --output "runs/trial-$(date +%Y%m%d-%H%M%S).jsonl"
```

Сценарий выставляет блоки, запускает цикл светофора и поднимает стрелу через
3,5 секунды времени симуляции после перехода в ожидание. Для ручного судейства:

```bash
ros2 run referee_console sim_track_control layout --random
ros2 run referee_console sim_track_control light cycle
# После остановки перед шлагбаумом:
ros2 run referee_console sim_track_control gate open
```

Наблюдение, запись данных и остановка:

```bash
ros2 topic echo /race/status --full-length
```

```bash
ros2 bag record --use-sim-time -o "runs/bag-$(date +%Y%m%d-%H%M%S)" --topics \
  /clock /camera/image_raw /camera/camera_info /scan /odom /imu /cmd_vel /race/status
```

```bash
ros2 service call /race/estop std_srvs/srv/Trigger '{}'
```

Просмотр сохранённого фрагмента с датчиками. Используй отдельный домен,
чтобы воспроизведение не подавало команды в запущенный симулятор.

```bash
export ROVER_SIM_DOMAIN=79
source tools/sim-env.bash
ros2 bag info runs/sensor-sample
ros2 bag play runs/sensor-sample --topics /camera/image_raw /scan /odom /imu /race/status
```
