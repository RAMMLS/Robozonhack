# Robozonhack: автоматизированный сортировщик товаров

Репозиторий подготовлен под командную работу по треку "Конструкция автоматизированного сортировщика товаров сортировочного центра". Цель проекта - инженерно описать и проверить в симуляции модульную систему сортировки: прием товара, движение по конвейеру, идентификация, маршрутизация в тару, контроль заторов и сбор метрик.

## Быстрый старт

Для разработки ROS 2 части используем стабильный `ROS 2 Jazzy` под `Ubuntu 24.04`, потому что это LTS-релиз с поддержкой до мая 2029 года. Официальные ссылки: [список ROS 2 дистрибутивов](https://docs.ros.org/en/kilted/Releases.html) и [установка Jazzy на Ubuntu](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html).

```powershell
docker compose -f docker/compose.yaml build
docker compose -f docker/compose.yaml run --rm ros2
```

Внутри контейнера:

```bash
source /opt/ros/jazzy/setup.bash
cd /workspace/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch robozon_sorter_sim sorter_sim.launch.py use_gazebo:=false
```

Для запуска через PowerShell-скрипты:

```powershell
.\scripts\ros2_build.ps1
.\scripts\ros2_launch_sim.ps1
```

## Структура репозитория

| Путь | Для кого | Что хранится |
| --- | --- | --- |
| `product/` | Product / PM | ТЗ, цели, критерии приемки, метрики, backlog |
| `docs/architecture/` | Все команды | Архитектура сортировщика и концепция склада PZPN |
| `ml/` | ML команда | Контракт данных, место под датасеты, эксперименты, модели |
| `simulation/` | Simulation / robotics | Сценарии склада, runbook, артефакты симуляции |
| `ros2_ws/` | ROS 2 команда | Colcon workspace и пакет `robozon_sorter_sim` |
| `docker/` | DevOps / все | Контейнерная среда ROS 2 Jazzy |
| `scripts/` | Все | Удобные команды сборки и запуска |

## Базовая идея конструкции

Сортировщик строится как Ozon-like модульная линия:

1. Приемочный участок подает товары на нормализующий конвейер.
2. Сингулятор выстраивает mixed infeed в single-file поток.
3. DWS/ОВХ-станция читает barcode, вес, габариты и sortability.
4. WMS/WCS назначает доставочное направление, тарный ящик и технологию сортировки.
5. Narrow-Belt Sorter или 3D-сортер отправляет товар/тару на направление.
6. Конвейерные зоны работают с независимым управлением скорости, чтобы изолировать затор.
7. Накопители и тара фиксируют загрузку, ошибки маршрутизации и потребность в смене контейнера.

## Контракты между командами

- Product задает сценарии, KPI, ограничения и критерии демонстрации.
- ML публикует результат распознавания в формате `ml/data_contracts/product_item.schema.json`.
- Simulation использует сценарии из `simulation/scenarios/` и ROS-топики, описанные в `ros2_ws/README.md`.
- ROS 2 пакет сейчас моделирует поток товаров, маршрутизацию по линиям, состояние конвейера и метрики. Его можно расширять физикой Gazebo, датчиками и роботами-перекладчиками.

## Проверка готовности

```powershell
python scripts/generate_sorter_world.py
python scripts/render_scene_preview.py
python -m compileall ros2_ws/src/robozon_sorter_sim
git status --short
```

The Gazebo world is generated from `simulation/scenarios/pzpn_warehouse.yaml` `layout.modules[]`. Edit the YAML modules first, then regenerate assets with `.\scripts\generate_assets.ps1`.
