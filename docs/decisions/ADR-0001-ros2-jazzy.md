# ADR-0001: базовая ROS 2 среда

## Статус

Принято.

## Решение

Для симуляции используем `ROS 2 Jazzy` и контейнер на базе `osrf/ros:jazzy-desktop-full`.

## Почему так

- Jazzy поддерживает Ubuntu 24.04 как Tier 1 платформу.
- Jazzy является долгосрочным релизом и поддерживается до мая 2029 года.
- Rolling не подходит для хакатонной командной разработки, потому что может получать breaking changes.
- Контейнер позволяет команде на Windows, Linux и WSL держать одинаковую среду.

Официальные источники:

- [ROS 2 distributions](https://docs.ros.org/en/kilted/Releases.html)
- [ROS 2 Jazzy Ubuntu installation](https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html)

## Последствия

- Основной таргет симуляции: Ubuntu 24.04 / Docker.
- ROS 2 workspace находится в `ros2_ws/`.
- Gazebo запускается опционально через аргумент `use_gazebo:=true`.

