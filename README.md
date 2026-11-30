# Плоттер SO-101 для листа А4

Два горизонтальных звена перемещают маркер по листу, а каретка поднимает его между штрихами. Длины звеньев — 185 и 170 мм. В MuJoCo плоттер касается всех 35 точек сетки, обводит лист и рисует квадрат и окружность. На проверенной траектории максимальное отклонение кончика в плоскости листа составило 0,396 мм.

[Посмотреть рисунок](results/mujoco/drawing.png) · [Открыть сборку STEP](cad/assembly.step) · [Прочитать расчёт](docs/REPORT.md)

## Запустить рисунок в MuJoCo

Команды выполняются из корня проекта. Для Linux с Python 3.12:

```sh
python3 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python verification/check.py --view --output build/drawing
```

В Windows PowerShell можно запустить тот же пример:

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe verification/check.py --view --output build/drawing
```

Маркер сначала обходит сетку 5 × 7, затем рисует контур А4, квадрат со стороной 40 мм и окружность радиусом 35 мм. Прогон занимает около трёх минут модельного времени. Для проверки без окна уберите `--view`.

В `build/drawing/summary.json` смотрите `passed`, число достигнутых точек, ошибки и контакты. В `trace.csv` записаны заданные и фактические координаты на каждом шаге. В той же папке появятся PNG и PDF. Чтобы распечатать след в натуральную величину, выберите лист A3 и масштаб 100%. [Результаты из репозитория](results/mujoco/)

## Показать движения в Gazebo

Нужны Ubuntu 24.04, ROS 2 Jazzy и Gazebo Harmonic с мостом ROS. Для сохранения кадров демонстрация использует Pillow. В новом терминале с системным Python выполните:

```sh
sudo apt install ros-jazzy-ros-gz python3-pil
source /opt/ros/jazzy/setup.bash
ros2 launch "$PWD/gazebo/plotter.launch.py" output:=/tmp/so101-gazebo.json
```

В окне по очереди двигаются плечо, локоть и каретка. В последней позе маркер опускается в центр листа. Чтобы сохранить три кадра, добавьте к команде `snapshots:=/tmp/so101-frames`. Для проверки без окна используйте `headless:=true`. Сверить координаты можно с [записью шести поз](results/gazebo/gazebo.json).

## Запустить оба симулятора через Docker

Для первой сборки нужен интернет. Размер проверенного образа для `linux/amd64` по данным Docker — 8,69 ГБ. Из корня проекта выполните:

```sh
docker compose build
docker compose up -d
```

Откройте [рабочий стол](http://localhost:6080/vnc.html), нажмите **Connect** и введите пароль `student`. Если порт 6080 занят, укажите `SO101_PORT=6081` в файле `.env` перед запуском. Рабочий стол тогда откроется на порту 6081.

В терминале рабочего стола можно запустить рисунок и после его завершения открыть Gazebo:

```sh
/opt/lerobot-venv/bin/python /project/verification/check.py --view --output /tmp/so101-mujoco
source /opt/ros/jazzy/setup.bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch /project/gazebo/plotter.launch.py
```

Репозиторий смонтирован в `/project` только для чтения. Чтобы забрать новый рисунок на компьютер, до остановки контейнера выполните на хосте `docker compose cp so101:/tmp/so101-mujoco ./so101-mujoco-output`. Завершите работу командой `docker compose down`.

## Файлы проекта

| Что нужно | Где открыть |
|---|---|
| Размеры звеньев, пределы суставов, положение листа | [Параметры](design/candidate.json) и [геометрия деталей](design/model.py) |
| Проверка расчёта, сборки и приводов отдельными командами | [Технические заметки](docs/SOL.md) |
| Обмер STEP и вид сборки | [Размеры](results/cad.json) и [вид с подписями](results/assembly.png) |
| Подготовка к сдаче | [Пункты ТЗ](docs/PLAN.md), [план выступления](docs/DEFENSE.md) и [состав команды](docs/TEAM.md) |
