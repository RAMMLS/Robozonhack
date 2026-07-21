# RH3D RevD — handoff в Shapr3D

Дата: 2026-07-21  
Единицы STEP: миллиметры. X — к Robozon Track 2, C — +Y, D — −Y, Z — вверх.

## Основные файлы

Основной файл для импорта в Shapr3D — единая точная сборка без LOD-подмен:

`generated_revD/step/assemblies/RH3D-ASM-000_MASTER_FULL_DETAIL_revD.step`

В ней зафиксировано одно физически возможное каноническое рабочее состояние.
Альтернативные active/service-положения не наложены поверх рабочих деталей,
а экспортированы отдельными STEP для последующей анимации.

Самый быстрый обзор всей топологии, координатно точный LOD:

`generated_revD/step/assemblies/RH3D-ASM-000_full_pipeline_LOD_revD.step`

Детальный просмотр без 64 плит основания:

`generated_revD/step/assemblies/RH3D-ASM-000_full_pipeline_review_nobase_revD.step`

Каноническая exact-сборка, геометрически эквивалентная master:

`generated_revD/step/assemblies/RH3D-ASM-000_full_presort_system_revD.step`

Три состояния маршрута:

- `RH3D-ASM-000_full_route_B_revD.step`;
- `RH3D-ASM-000_full_route_C_revD.step`;
- `RH3D-ASM-000_full_route_D_revD.step`.

Команда macOS:

```bash
open -a Shapr3D \
  "/Users/rammls/Projects/Robozonhack/tz/print_ready_cad/generated_revD/step/assemblies/RH3D-ASM-000_MASTER_FULL_DETAIL_revD.step"
```

MASTER_FULL_DETAIL содержит точные тела, крепёж и покупные компоненты RevD.
LOD повторяет координаты и маршруты, но намеренно заменяет крепёж, камеры и
подшипники простыми оболочками и нужен только для быстрого обзора. Для
анимационных состояний импортируйте отдельные STEP узлов.

Локальный интерактивный review:

`http://127.0.0.1:4178/?dir=/Users/rammls/Projects/Robozonhack/tz/print_ready_cad/generated_revD&file=step/assemblies/RH3D-ASM-000_MASTER_FULL_DETAIL_revD.step`

Импорт exact-файла размером 731 MB требует заметно больше памяти и времени.
Если CAD Viewer не отрисовывает его в браузере, это не означает повреждение
STEP: используйте Shapr3D, а для ориентации сначала откройте LOD. Браузерный
snapshot exact-файла превышает строковый лимит Node/Playwright; layout отдельно
проверен по координатно эквивалентному LOD, а exact STEP — обратным импортом
CadQuery (`7362/7362` валидных solids).

Контрольные суммы, итоговые количества и найденные/исправленные коллизии:

`RH3D_revD_release_audit.md`

## Маршруты

Основная линия:

`A → CV 6-side → ZPA buffer → divert C → divert D → B center → external Robozon Track 2`

C:

`powered nosebar → takeaway → active centering → strap stabilizer → outfeed → powered corner → ZPA 1 → ZPA 2/manual pick`

D:

`powered nosebar → takeaway → active centering → carton stabilizer → outfeed → powered corner east → east ZPA → powered corner north → north ZPA ×4 → 45° permission merge → B/Track 2`

В RevD нет единого выдуманного выхода после 400-направленного сортировщика.
Стабилизированный D возвращается перед Track 2; C имеет законченный терминал.

## Кинематические STEP

- `RH3D-ASM-040_divert_C_neutral/active_revD.step`;
- `RH3D-ASM-050_divert_D_neutral/active_revD.step`;
- `RH3D-ASM-065_centering_C_open/working/service_revD.step`;
- `RH3D-ASM-066_repack_C_open/tensioned/service_revD.step`;
- `RH3D-ASM-075_centering_D_open/working/service_revD.step`;
- `RH3D-ASM-076_repack_D_open/folded/service_revD.step`.

Численные оси и пределы:

`generated_revD/bom/RH3D_kinematics_revD.json`

Для ручной анимации импортируйте состояния в разные папки, совместите
неподвижную раму по трём точкам, оставьте один экземпляр рамы и используйте
разность `Transform` подвижных тел. Shapr3D проверяет сборку, но не заменяет
динамический contact solver.

Для D-лопаток ось шарнира — X. Левая и правая лопатки должны вращаться
зеркально **вверх и внутрь**: `open=0°`, `folded=78°`, `service=105°`.
Не инвертируйте знак в Shapr3D: sweep 0…105° проверен с `Zmin ≥ 82.5 мм`;
вращение вниз проходит через транспортную деку.

## Рекомендуемое дерево

1. `00_FOUNDATION`
2. `10_MAIN_A`
3. `20_CV_6SIDE`
4. `30_ZPA_BUFFER`
5. `40_DIVERT_C`
6. `50_DIVERT_D`
7. `60_ROUTE_C`
8. `70_ROUTE_D_REPACK`
9. `80_ROUTE_D_RETURN_MERGE`
10. `90_EXTERNAL_TRACK2`
11. `100_GUARDS`
12. `105_COMPUTE_3xPI5_ARDUINO`
13. `106_DISTRIBUTED_DRIVER_PODS_x7`
14. `110_FASTENERS`
15. `120_PRODUCTS_FOR_REVIEW`

Не объединяйте тела до проверки состояний. Сначала сохраните копию `.shapr`.

## Критические посадки

| Узел | Посадка |
|---|---:|
| Движущиеся сопряжения | 0.4 мм |
| M3 проходное | Ø3.4 |
| M4 проходное | Ø4.4 |
| M3 heat-set | OD Ø4.6 / pilot Ø4.2 |
| M4 heat-set | OD Ø5.6 / pilot Ø5.2 |
| Вал Ø4 / барабан | Ø4.2 |
| 624ZZ | Ø13.4 под Ø13 |
| 625ZZ | Ø16.4 под Ø16 |
| Ось ролика Ø2 | Ø2.4 |
| Divert ролик / лента | 64 / 65 |

Nyloc в шарнирах затягивается только до устранения осевого люфта.

## Последовательность сборки

1. Стянуть снизу 64 плиты основания.
2. Выставить основную линию без лент.
3. Собрать барабаны, Ø4 валы и 624ZZ.
4. Натянуть главные ленты, выставить Z=82.
5. Собрать cassette/tie-bar C/D в нейтрали.
6. Установить приводные nosebar-переходы.
7. Собрать C/D и проверить непрерывную поддержку тест-бруском.
8. Собрать центраторы: Ø5, 625ZZ, T8, каретки, NEMA.
9. Собрать strap-stabilizer C в состоянии `open`.
10. Собрать carton-stabilizer D в состоянии `open`.
11. Установить угловые pop-up столы и ZPA-возврат.
12. Выставить 45° merge в ось B.
13. Собрать шестикамерный портал и нижнее окно.
14. Установить трёхъярусный шкаф 3×Pi 5/Arduino, семь driver-pod, лотки и E-stop.
15. Проверить RS485 termination, heartbeat и отключение всех 28 H-bridge.
16. Проверить маршруты вручную без питания.
17. Подключить раздельные 24 V sensors/LED, 12 V motor, 6 V servo,
    три 5.1 V Pi и защищённую 5 V Arduino-ветвь.

## До печати

- распечатать coupons Ø3.4, Ø4.2, Ø4.4, Ø13.4, Ø16.4 и M3 heat-set;
- сверить фактические MG996R и мотор-редукторы;
- проверить Camera Module 3, козырёк и радиус CSI;
- проверить направление каждого барабана;
- убедиться, что все опоры касаются основания и не попали на шов;
- dry-run без груза, затем мягкий макет, затем максимальный envelope.

CAD не доказывает тяговое усилие, трение, повторяемость MG996R, складывание
конкретного картона, адгезию скотча или промышленную безопасность.

## Передача через Git

Полный `generated_revD` занимает около 4.9 GiB. Точные full-route/master STEP и
scanner STEP превышают обычный лимит GitHub 100 MB на файл. Не выполняйте
обычный push каталога без предварительной настройки Git LFS или отдельного
release/artifact-хранилища.

Актуальная справка GitHub:
[About large files on GitHub](https://docs.github.com/en/repositories/working-with-files/managing-large-files/about-large-files-on-github).

Для быстрого code-review достаточно хранить в обычном Git генератор,
спецификации, BOM, validation, SVG/PNG и 4-МБ LOD STEP. Точные тяжёлые STEP
следует отслеживать через Git LFS; не создавайте ZIP в репозитории — он не
решит лимит и ухудшит диффы.

Рекомендуемая команда для отдельного согласованного командой коммита:

```bash
git lfs install
git lfs track "tz/print_ready_cad/generated_revD/step/assemblies/*.step"
git add .gitattributes
```

После этого каждый участник команды должен установить Git LFS до clone/pull.
Эти команды в текущем выпуске намеренно не выполнялись автоматически.
