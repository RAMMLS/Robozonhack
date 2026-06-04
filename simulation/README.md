# Simulation зона

Эта зона отвечает за сценарии, визуализацию и проверку поведения сортировщика.

## Сценарии

Основной стартовый сценарий: `scenarios/pzpn_warehouse.yaml`.

Он описывает:

- зоны склада;
- линии сортировки;
- продуктовый микс;
- Ozon-like контур: сингулятор, DWS/ОВХ, WMS, NBS и 3D-сортер;
- тарные ящики и доставочные направления;
- параметры конвейера;
- вероятность заторов;
- лимиты тары.

## ROS 2 запуск

Before launching after layout changes, regenerate generated assets:

```bash
python scripts/generate_sorter_world.py
python scripts/render_scene_preview.py
```

```bash
source /opt/ros/jazzy/setup.bash
cd /workspace/ros2_ws
colcon build --symlink-install
source install/setup.bash
ros2 launch robozon_sorter_sim sorter_sim.launch.py use_gazebo:=false
```

Для визуальной сцены:

```bash
ros2 launch robozon_sorter_sim sorter_sim.launch.py use_gazebo:=true
```

## Топики

- `/sorter/items/infeed` - входящий поток товаров.
- `/sorter/items/singulated` - поток после сингулятора.
- `/sorter/items/scanned` - DWS/ОВХ: barcode, вес, габариты, sortability.
- `/sorter/items/route_plan` - WMS-план: направление, тара, технология сортировки.
- `/sorter/items/routed` - решение контроллера сортировки.
- `/sorter/conveyor/state` - состояние многолинейной сети конвейеров.
- `/sorter/metrics` - метрики демо.
