# SO-101 рисует на А4

Учебный вариант настольного плоттера. Два привода класса STS3215 от SO-101 поворачивают звенья в горизонтальной плоскости, а вертикальная каретка поднимает маркер. В MuJoCo проверены все 35 точек листа, замкнутый контур, квадрат 40 мм и окружность радиуса 35 мм. Максимальная измеренная ошибка при рисовании в XY составила 0,396 мм.

| Что открыть | Файл |
|---|---|
| Обоснование, кинематика, результаты и допущения | [Расчёт и проверка](docs/REPORT.md) |
| Сборка из 24 именованных деталей | [STEP](cad/assembly.step) · [вид сборки](results/assembly.png) |
| Измеренный след в масштабе 1:1 | [PDF](results/mujoco/drawing.pdf) · [PNG](results/mujoco/drawing.png) |
| Контрольные позы и кадры | [Gazebo](results/gazebo/), [проверка приводов MuJoCo](results/mujoco-actuators.json) |
| Материалы защиты | [Сценарий на 8 минут](docs/DEFENSE.md) · [Лист команды](docs/TEAM.md) |

## Быстрый запуск MuJoCo

Linux, Python 3.12–3.14 с `venv`. Команды выполнять из корня проекта.

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python design/generate.py --check
python verification/layout.py --csv /tmp/so101-targets.csv
python mujoco/run.py --exercise /tmp/so101-actuators.json
python verification/check.py --output /tmp/so101-mujoco
```

Проверка А4 создаёт `summary.json`, полный `trace.csv`, `drawing.pdf` и `drawing.png`. При превышении критериев сводка сохраняется, а программа возвращает ненулевой код. Для печати PDF в масштабе 1:1 используйте A3 и масштаб 100%. Архивный `results/mujoco/trace.csv.gz` содержит полный журнал итогового прогона. Чтобы посмотреть начальную позу, выполните `python mujoco/run.py --view`. Чтобы увидеть движение и появление следа, выполните `python verification/check.py --view --output /tmp/so101-mujoco-view`. Демонстрация занимает около трёх минут симуляции.

## Gazebo Harmonic и ROS 2 Jazzy

На Ubuntu 24.04 с установленным ROS 2 Jazzy требуются `ros-jazzy-ros-gz` и графический сеанс для окна. Робот загружается из URDF. Демонстрация последовательно двигает три привода и завершает движение на листе. Файл результата содержит положения, опубликованные самим Gazebo.

```sh
sudo apt install ros-jazzy-ros-gz
source /opt/ros/jazzy/setup.bash
ros2 launch "$PWD/gazebo/plotter.launch.py" output:=/tmp/so101-gazebo.json
```

Проверка без графического окна и запись кадров доступны отдельными командами.

```sh
ros2 launch "$PWD/gazebo/plotter.launch.py" headless:=true output:=/tmp/so101-gazebo.json
ros2 launch "$PWD/gazebo/plotter.launch.py" output:=/tmp/so101-gazebo.json snapshots:=/tmp/so101-frames
```

## Запуск в учебном Docker

При первой сборке нужен интернет. Для графического запуска откройте [рабочий стол контейнера](http://localhost:6080/vnc.html) и введите учебный пароль `student`. В терминале рабочего стола доступны исходные демонстрации `so101sim` и `so101wave`.

```sh
docker compose build
docker compose up -d
```

Плоттер и проверка в терминале рабочего стола контейнера.

```sh
/opt/lerobot-venv/bin/python /project/verification/check.py --view --output /tmp/so101-mujoco
source /opt/ros/jazzy/setup.bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch /project/gazebo/plotter.launch.py
```

Из терминала на хосте можно сохранить прогон в доступную на запись папку. В базовом сервисе `/project` доступен на чтение.

```sh
mkdir -p /tmp/so101-mujoco
docker compose run --rm --no-deps -v /tmp/so101-mujoco:/results \
  --entrypoint /opt/lerobot-venv/bin/python so101 \
  /project/verification/check.py --output /results
docker compose down
```

Если занят порт 6080, добавьте `SO101_PORT=6081` в `.env` и откройте рабочий стол на порту 6081.

## Пересборка геометрии и сравнение с исходным роботом

Размеры и пределы лежат в `design/candidate.json`. Детали, система координат и прямая кинематика находятся в `design/model.py`. MJCF, URDF и SDF обновляются командой `python design/generate.py`. CAD экспортируется из общих параметров Open CASCADE.

```sh
python -m pip install -r cad/requirements.txt
python cad/build.py
python cad/build.py --check
python cad/preview.py
```

Сравнение исходной руки требует `robotstudio_so101/so101.xml` и соседний каталог `assets` из MuJoCo Menagerie. В отчёте указан проверенный коммит и SHA-256 файла.

```sh
python verification/compare.py --stock /path/to/robotstudio_so101/so101.xml --output /tmp/so101-comparison
```

В учебном образе используйте `/opt/lerobot-venv/bin/python`, а для `--stock` задайте `/opt/mujoco_menagerie/robotstudio_so101/so101.xml`.
