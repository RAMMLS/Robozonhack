# Backend

Эта папка отвечает за backend-часть Track 3 между CV и исполнительной частью.
Задача backend сейчас простая и прикладная: принять решение от CV, понять,
хватает ли качества и времени на обработку товара, выбрать целевую зону `B`,
`C` или `D`, а затем посчитать момент отправки команды на исполнительный
механизм.

## Текущий состав модуля

- `CMakeLists.txt` и `CMakePresets.json` - отдельная сборка backend-модуля.
- `include/backend/types.hpp` - общие типы данных backend.
- `include/backend/router.hpp` и `src/router.cpp` - логика выбора зоны.
- `include/backend/scheduler.hpp` и `src/scheduler.cpp` - расчет времени
  команды.
- `include/backend/controller_sink.hpp` - интерфейс будущего внешнего
  исполнителя.
- `include/backend/cv_payload.hpp` - минимальный transport payload от CV.
- `include/backend/input_adapter.hpp` и `src/input_adapter.cpp` - перевод
  `CvPredictionPayload` во внутренний `DetectionInput`.
- `include/backend/json_codec.hpp` и `src/json_codec.cpp` - разбор входного
  JSON и сериализация итогового ответа backend.
- `include/backend/backend_response.hpp` и `src/backend_response.cpp` - единый
  внешний выход backend.
- `include/backend/http_adapter.hpp` и `src/http_adapter.cpp` - тонкий
  HTTP/JSON-адаптер поверх backend-core.
- `include/backend/pipeline.hpp` и `src/pipeline.cpp` - сквозной конвейер
  `JSON -> payload -> DetectionInput -> RouteSelection -> ScheduledCommand ->
  BackendResponse`.
- `src/smoke_main.cpp` - простой локальный прогон без ROS 2.
- `src/http_main.cpp` - минимальный локальный HTTP-сервер для приема
  `POST /predict`.
- `tests/test_main.cpp` - проверки маршрутизации, тайминга, JSON-кодека и
  HTTP-контракта.
- `examples/sample_detection.json` - пример входного payload.
- `examples/sample_response.json` - пример единого выходного JSON.

## Основные типы данных

В `include/backend/types.hpp` лежит вся базовая модель.

- `DetectionInput` - вход backend. Содержит идентификаторы товара, время
  наблюдения, позицию на конвейере, скорость ленты, задержку инференса,
  confidence, размеры, признак круглого сечения и опциональные поля
  `classification_result` и `predicted_route`.
- `CvPredictionPayload` - минимальный transport-слой для данных от CV, где
  каноническим полем маршрута является `route`.
- `BackendResponse` - единый внешний ответ backend, который можно отдавать
  дальше в HTTP-слой, симуляцию или логирование без раскрытия внутренних
  структур.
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
3. Если пришел готовый `predicted_route`, backend использует его как
   приоритетный маршрут.
4. Если `predicted_route` нет, но есть `classification_result`, backend строит
   зону из него.
5. Если нет ни `predicted_route`, ни `classification_result`, backend пытается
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

Сейчас backend работает как цепочка из пяти шагов:

1. `parse_cv_prediction_json(...)` разбирает сырой JSON в `CvPredictionPayload`.
2. `detection_input_from_payload(...)` собирает `DetectionInput`.
3. `select_target_zone(...)` делает `RouteSelection`.
4. `schedule_command(...)` делает `ScheduledCommand`.
5. `make_backend_response(...)` собирает единый `BackendResponse`.

В виде потока это выглядит так:

`JSON -> CvPredictionPayload -> DetectionInput -> RouteSelection -> ScheduledCommand -> BackendResponse`

Для удобства этот сквозной путь уже собран в `process_prediction_json(...)`.

## HTTP-вход

Поверх core уже лежит минимальный HTTP-слой.

- `parse_http_request(...)` разбирает сырой HTTP-запрос в `HttpRequest`.
- `handle_http_request(...)` валидирует метод, путь и `Content-Type`, затем
  передает `body` в `process_prediction_json(...)`.
- `serialize_http_response(...)` собирает готовый HTTP-ответ с JSON-телом.
- `backend_http_server` - это тонкая dev-обертка над этим адаптером, без
  внешних библиотек и без привязки к ROS 2.
- `backend_http_server` сейчас собирается на Unix-подобных системах
  (`macOS`, `Linux`).

Сейчас поддерживается один endpoint:

- `POST /predict`

Ожидается `Content-Type: application/json` и JSON в формате, описанном в
`docs/cv_prediction_minimal.schema.json`.

Типовые HTTP-статусы сейчас такие:

- `200` - вход корректный, backend вернул итоговое решение.
- `400` - запрос синтаксически или содержательно невалиден.
- `404` - запрошен неподдерживаемый endpoint.
- `405` - использован неподдерживаемый HTTP-метод.
- `415` - неверный `Content-Type`.

Это именно минимальный локальный входной слой для разработки и интеграции.
Он однопоточный, обрабатывает соединения последовательно и не претендует на
роль production-ready HTTP-сервера.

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
./backend/build/backend_http_server --port 8081
```

Или из папки `backend/`:

```bash
cmake --preset dev
cmake --build --preset dev
ctest --preset dev
./build/backend_smoke
./build/backend_http_server --port 8081
```

Локальная проверка HTTP-входа:

```bash
curl -X POST http://127.0.0.1:8081/predict \
  -H 'Content-Type: application/json' \
  --data @examples/sample_detection.json
```
