# Backend

Эта папка отвечает за backend-часть Track 3 между CV и исполнительной частью.
Задача backend сейчас простая и прикладная: принять решение от CV, понять,
хватает ли качества и времени на обработку товара, выбрать целевую зону `B`,
`C` или `D`, а затем посчитать момент отправки команды на исполнительный
механизм.

## Что backend должен делать сейчас

Сейчас backend не должен пытаться решать всю задачу CV и не должен сразу
становиться ROS 2 приложением. Первый рабочий этап такой:

1. Принять от CV минимальный payload:
   `item_id`, `run_id`, `observed_at`, `position`, `belt_speed`, `latency`,
   `confidence`, а также либо готовый `route`, либо признаки, по которым
   маршрут можно вывести.
2. Превратить входные данные в внутреннюю структуру `DetectionInput`.
3. Выбрать зону `B/C/D` по приоритету правил из PDF.
4. Посчитать, когда именно нужно подать команду на разделитель.
5. Явно пометить нештатные случаи:
   `low_confidence`, `missing_route_data`, `late_decision`, `invalid_input`.
6. Подготовить выходную структуру, которую потом можно отправить либо в
   симуляцию, либо в реальный контроллер.

Именно это уже и заложено в текущем C++ каркасе.

## Что делать далее по backend

Следующий шаг по этой папке должен быть не в сторону сложной инфраструктуры, а
в сторону завершения прикладного контура:

1. Зафиксировать единый контракт `CV -> backend`.
   Канонический минимум для backend:
   `item_id`, `run_id`, `observed_at_s`, `position_along_conveyor_m`,
   `belt_speed_mps`, `inference_latency_s`, `confidence` и `route`.
   Если `route` нет, backend может временно работать от
   `dimensions_mm + has_round_section`.
2. Добавить тонкий adapter, который будет читать JSON или ROS 2 сообщение и
   собирать из него `DetectionInput`.
3. Определить финальный выход backend:
   `target_zone`, `command_time_s`, `decision_ready_time_s`,
   `predicted_arrival_time_s`, `slack_time_s`, `status`, `reason`.
4. Сделать sink для симуляции:
   пока не реальный привод, а адаптер, который принимает `ScheduledCommand` и
   передает команду в симуляционный слой.
5. После этого уже связывать backend с общим ROS 2 / Gazebo контуром.

Иначе говоря, сейчас правильная работа для backend это:
`payload от CV -> RouteSelection -> ScheduledCommand -> adapter/sink`.

## Текущий состав модуля

- `CMakeLists.txt` и `CMakePresets.json` - отдельная сборка backend-модуля.
- `include/backend/types.hpp` - общие типы данных backend.
- `include/backend/router.hpp` и `src/router.cpp` - логика выбора зоны.
- `include/backend/scheduler.hpp` и `src/scheduler.cpp` - расчет времени
  команды.
- `include/backend/controller_sink.hpp` - интерфейс будущего внешнего
  исполнителя.
- `src/smoke_main.cpp` - простой локальный прогон без ROS 2.
- `tests/test_main.cpp` - базовые проверки маршрутизации и тайминга.
- `docs/integration_contract.md` - первый контракт между CV и backend.
- `examples/sample_detection.json` - пример входного payload.

## Основные типы данных

В `include/backend/types.hpp` лежит вся базовая модель.

- `DetectionInput` - вход backend. Содержит идентификаторы товара, время
  наблюдения, позицию на конвейере, скорость ленты, задержку инференса,
  confidence, размеры, признак круглого сечения и опциональные поля
  `classification_result` и `route_hint`.
- `RoutingPolicy` - политика выбора маршрута. Сейчас здесь задаются порог
  confidence и допустимые размеры для основного сортировщика.
- `RouteSelection` - результат маршрутизации. Здесь backend уже знает, в какую
  зону надо вести товар, почему принято такое решение и когда решение стало
  готово.
- `StageLayout` - координаты зон `B`, `C`, `D` вдоль конвейера.
- `TimingParameters` - задержки исполнительной части:
  latency актуатора, время набора угла и safety margin.
- `ScheduledCommand` - финальный расчет backend, который уже можно передавать
  в симуляцию или контроллер.

## Как работает маршрутизация

Маршрутизация реализована в `include/backend/router.hpp` и `src/router.cpp`.

### `classify_by_pdf_rules(...)`

Эта функция применяет правила из PDF напрямую к геометрии объекта.

Порядок такой:

1. Если хотя бы один размер меньше минимума или больше максимума, вернуть
   `ClassificationResult::oversize`.
2. Если по габаритам объект проходит, но у него есть круглое сечение, вернуть
   `ClassificationResult::repack_required`.
3. Иначе вернуть `ClassificationResult::sortable`.

Тем самым в коде уже соблюден приоритет габаритов над круглым сечением.

### `route_from_classification(...)`

Эта функция делает простое отображение внутренней классификации в целевую зону:

- `sortable -> B`
- `oversize -> C`
- `repack_required -> D`

Она нужна как отдельный шаг, чтобы не смешивать понятие категории и понятие
физической выходной зоны.

### `select_target_zone(...)`

Это главная функция выбора маршрута.

Она работает по следующему порядку:

1. Заполняет `item_id`, `run_id` и вычисляет `decision_ready_time_s` как
   `observed_at_s + inference_latency_s`.
2. Если `confidence` ниже порога из `RoutingPolicy`, решение блокируется со
   статусом `low_confidence`.
3. Если пришел готовый `route_hint`, backend использует его как приоритетный
   маршрут.
4. Если `route_hint` нет, но есть `classification_result`, backend строит зону
   из него.
5. Если нет ни `route_hint`, ни `classification_result`, backend пытается
   вывести маршрут сам по `dimensions_mm` и `has_round_section`.
6. Если даже для этого нет валидных данных, возвращается
   `missing_route_data`.

Это и есть текущая точка принятия решения в backend.

## Как работает расчет времени команды

Тайминг реализован в `include/backend/scheduler.hpp` и `src/scheduler.cpp`.

### `stage_position_for_zone(...)`

Функция возвращает координату нужной зоны вдоль конвейера:

- для `B` берется `layout.zone_b_position_m`
- для `C` берется `layout.zone_c_position_m`
- для `D` берется `layout.zone_d_position_m`

Это изолированный технический шаг, чтобы расчет тайминга не хардкодил координаты.

### `schedule_command(...)`

Это главная функция тайминга.

Она делает следующее:

1. Копирует в `ScheduledCommand` идентификаторы, зону, статус и причину из
   `RouteSelection`.
2. Если зона вообще не выбрана, просто возвращает команду без дальнейшего
   расчета.
3. Проверяет, что `belt_speed_mps > 0`. Если нет, возвращает `invalid_input`.
4. Определяет координату целевой зоны через `stage_position_for_zone(...)`.
5. Проверяет, не прошел ли товар уже нужную зону. Если прошел, возвращает
   `invalid_input`.
6. Считает время до зоны по формуле:
   `(stage_position_m - position_along_conveyor_m) / belt_speed_mps`.
7. Считает, сколько нужно времени на срабатывание исполнительной части:
   `actuator_latency_s + angle_settle_time_s + safety_margin_s`.
8. Считает прогноз прихода товара в зону:
   `predicted_arrival_time_s = observed_at_s + time_to_stage_s`.
9. Считает момент подачи команды:
   `command_time_s = predicted_arrival_time_s - actuation_lead_s`.
10. Считает запас времени:
    `slack_time_s = command_time_s - decision_ready_time_s`.
11. Если запас меньше нуля, backend помечает ситуацию как `late_decision` и
    фиксирует, что решение пришло слишком поздно.

Таким образом `schedule_command(...)` превращает абстрактное решение "вести в
зону D" в конкретную команду "подай воздействие в такой-то момент времени".

## Полный путь данных в текущем каркасе

Сейчас backend работает как цепочка из трех шагов:

1. Внешний слой собирает `DetectionInput`.
2. `select_target_zone(...)` делает `RouteSelection`.
3. `schedule_command(...)` делает `ScheduledCommand`.

В виде потока это выглядит так:

`DetectionInput -> RouteSelection -> ScheduledCommand`

Именно этот контур и нужно довести до интеграции с симуляцией в первую очередь.

## Зависимости

Текущий каркас намеренно легкий:

- `cmake >= 3.21`
- `gcc`, `clang` или другой компилятор с `C++20`
- без внешних runtime-зависимостей

Это позволяет развивать ядро backend независимо от ROS 2, Gazebo и CV-модели.

## Сборка и запуск

Из корня репозитория:

```bash
cmake -S backend -B backend/build
cmake --build backend/build
ctest --test-dir backend/build --output-on-failure
./backend/build/backend_smoke
```

Или из папки `backend/`:

```bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
./build/backend_smoke
```
