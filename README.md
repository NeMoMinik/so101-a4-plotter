# Плоттер SO-101 для листа А4

<p align="center">
  <img src="results/assembly.png" alt="Сборка плоттера SO-101" width="800">
</p>

Маркерный плоттер на базе SO-101 с рабочим полем 210 × 297 мм

[![STEP](https://img.shields.io/badge/STEP-315B78?style=flat-square)](cad/assembly.step) [![Рисунок](https://img.shields.io/badge/%D0%A0%D0%B8%D1%81%D1%83%D0%BD%D0%BE%D0%BA-2E695D?style=flat-square)](results/mujoco/drawing.png) [![Расчёт](https://img.shields.io/badge/%D0%A0%D0%B0%D1%81%D1%87%D1%91%D1%82-595570?style=flat-square)](docs/REPORT.md)

## Содержание

- [Конструкция](#конструкция)
- [Быстрый старт](#-быстрый-старт)
- [Локальный запуск](#локальный-запуск)
- [Структура проекта](#структура-проекта)
- [Тесты](#-тесты)

## Конструкция

Два поворотных звена перемещают маркер в плоскости листа. Вертикальная каретка опускает маркер для рисования и поднимает между штрихами.

```text
Основание → Плечо → Предплечье → Каретка с маркером
             ↻ 185 мм  ↻ 170 мм    ↕ 20 мм
```

| Параметр | Значение |
| --- | --- |
| Рабочее поле | 210 × 297 мм |
| Пределы плеча | −130°…+90° |
| Пределы локтя | +25°…+155° относительно плеча |
| Ход каретки | 0…20 мм |

[Параметры модели](design/candidate.json) · [Геометрия симуляторов](design/model.py) · [Исходник Fusion](cad/assembly.f3d)

## 🚀 Быстрый старт

Среда с MuJoCo и Gazebo запускается через Docker Compose. Для первой сборки нужен интернет.

```bash
docker compose build
docker compose up -d
```

[Рабочий стол](http://localhost:6080/vnc.html) доступен через noVNC. Подключение через **Connect**, пароль — `student`. Порт настраивается через `SO101_PORT` в `.env`.

Оба симулятора запускаются из терминала рабочего стола.

**MuJoCo**

```bash
/opt/lerobot-venv/bin/python /project/verification/check.py --view --output /tmp/so101-mujoco
```

**Gazebo**

```bash
source /opt/ros/jazzy/setup.bash
LIBGL_ALWAYS_SOFTWARE=1 ros2 launch /project/gazebo/plotter.launch.py
```

Копирование результатов MuJoCo и остановка контейнера (на хосте)

```bash
docker compose cp so101:/tmp/so101-mujoco ./so101-mujoco-output
docker compose down
```

## Локальный запуск

Рабочая директория — корень репозитория

### MuJoCo

**Linux, Python 3.12**

```bash
python3.12 -m venv .venv
. .venv/bin/activate
python -m pip install -r requirements.txt
python verification/check.py --view --output build/drawing
```

**Windows PowerShell**

```powershell
py -3.12 -m venv .venv
.\.venv\Scripts\python.exe -m pip install -r requirements.txt
.\.venv\Scripts\python.exe verification/check.py --view --output build/drawing
```

Флаг `--view` включает графическое окно. Результаты сохраняются в `build/drawing/`. [PDF для печати на А3 в масштабе 100%](results/mujoco/drawing.pdf)

### Gazebo

Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic и системный Python

```bash
sudo apt install ros-jazzy-ros-gz python3-pil
source /opt/ros/jazzy/setup.bash
ros2 launch "$PWD/gazebo/plotter.launch.py"
```

| Аргумент | Назначение |
| --- | --- |
| `headless:=true` | Запуск без графического окна |
| `snapshots:=/tmp/so101-frames` | Сохранение трёх кадров в графическом режиме |
| `output:=/tmp/so101-gazebo.json` | Путь к JSON с измерениями (значение по умолчанию) |

## Структура проекта

```text
so101-a4-plotter/
├── cad/            # Финальный STEP и редактируемая сборка Fusion
├── design/         # Размеры, кинематика и генерация моделей
├── mujoco/         # Модель робота, сцена и проверка приводов
├── gazebo/         # URDF, сцена и демонстрация движения
├── verification/   # Расчёт покрытия и проверка рисунка
├── results/        # Измерения, рисунок и снимки
├── tools/cad/      # Служебные скрипты для упрощённой сборки
├── docs/           # Расчёт и технические заметки
├── docker/         # Образ с обоими симуляторами
└── compose.yaml    # Запуск рабочего стола
```

[Технические заметки](docs/SOL.md)

## 🧪 Тесты

Сверка моделей и проверка достижимости точек на листе

```bash
python3 design/generate.py --check
python3 verification/layout.py
```

| Проверка | Результат | Файлы |
| --- | --- | --- |
| MuJoCo | 35/35 точек, контур А4, квадрат и окружность. Ошибка XY до 0,396 мм. Запрещённых контактов и выходов за пределы суставов нет | [Сводка](results/mujoco/summary.json) · [Рисунок](results/mujoco/drawing.png) |
| Gazebo | Положение маркера совпадает с расчётом в шести контрольных позах | [Координаты](results/gazebo/gazebo.json) · [Кадры](results/gazebo/) |
| Fusion | STEP открывается с 22 телами в четырёх группах. В 135 позах на листе пересечений объёмом свыше 0,001 мм³ нет | [STEP](cad/assembly.step) · [Отчёт](results/cad.json) |
