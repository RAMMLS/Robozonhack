# RH3D RevD — release audit

Дата: 2026-07-21  
Ветка: `codex/revd-engineering-rework`

## Результат

RevD собрана из `generate_print_ready.py` после финального инженерного QA.
Основной пакет находится в `generated_revD`.

| Контроль | Результат |
|---|---:|
| Уникальные печатные позиции | 196 |
| Печатные экземпляры | 608 |
| Assembly STEP | 36 |
| Part STEP / STL | 196 / 196 |
| Hardware ledger | 2 248 физических записей |
| Автоматические проверки | 706 |
| MASTER_FULL_DETAIL solids | 7 362 / 7 362 valid |
| MASTER_FULL_DETAIL bbox | 1600 × 1600 × 215 mm |
| MASTER_FULL_DETAIL / canonical exact delta | bbox 0.000000 mm; volume 0.000000 mm³ |
| Деталей больше 220×220×220 mm | 0 |
| Пустых файлов | 0 |
| Внешних STEP-ассетов с неверным SHA-256 | 0 |
| STEP без `END-ISO-10303-21` | 0 |

## Финальные инженерные исправления

- Рабочее положение зеркальных фальцевальных лопаток D унифицировано на
  `+78°/−78°`; сервисное положение `+105°/−105°`.
- 24 V исключены из моторной шины TB6612FNG: 24 V оставлены датчикам/LED,
  моторы питаются от отдельной 12 V шины.
- Добавлены отдельная 6 V servo-ветвь и три независимых 5.1 V DC/DC для трёх
  Raspberry Pi 5.
- Boolean QA обнаружил пересечение PTP switch с 12 V и 6 V блоками
  (`832` и `1280 mm³`). Switch перенесён на заднюю стенку; повторный тест
  шести силовых и 21 электронного тела дал `0` пересечений.
- Exact ASM-105 прошёл CadQuery round-trip: `280/280` solids valid.
- Проверка `6 power × 21 electronics` встроена в генератор как обязательный
  boolean-invariant; регрессия компоновки останавливает экспорт.
- Добавлен единый `RH3D-ASM-000_MASTER_FULL_DETAIL_revD.step`: точная сборка
  канонического рабочего состояния без LOD-геометрии и без наложения
  взаимоисключающих active/service-положений.
- Master прочитан обратно из записанного STEP: `7362/7362` solids valid,
  compound valid, объём `25 514 477.245534 mm³`.
- Exact snapshot ограничен лимитом строки Node/Playwright для 731-MB файла;
  системная компоновка визуально проверена по координатно эквивалентному LOD.

## Контрольные суммы

```text
413018cd272b282e058707e8c910a5ec3a95afa289bbc3fc8c7617fcc01b3dfe  RH3D-ASM-000_MASTER_FULL_DETAIL_revD.step
591f423dfeeecca87ca1703faeca191acc36a5a83bba458fbad0e8f1fa74b6f1  RH3D-ASM-000_full_pipeline_LOD_revD.step
9cb8f57d2be95bb34a5fde67e735b67b07cedc35912b928cca5deb5faebbda1f  RH3D-ASM-000_full_presort_system_revD.step
4c357d7d67804fbd0db5d2e82a36b6157d03aa6a1fed656c0170f3fa0a1f5c7f  RH3D-ASM-105_compute_cabinet_revD.step
546c60cc7bd3d5d04d2594ae1e25bf09ddcab35a3c4e614a77e971ab69c34180  RH3D_manifest_revD.json
7238a756718dda252c18d710c6ab6832e6e6fc520263fcb0bffda3311130c989  RH3D_print_bom_revD.csv
fc2699b364c43fe8e457174010d47c8980262a185361bf884a8c50ffffddba51  RH3D_validation_report_revD.md
```

## Открытие

```bash
open -a Shapr3D \
  "/Users/rammls/Projects/Robozonhack/tz/print_ready_cad/generated_revD/step/assemblies/RH3D-ASM-000_MASTER_FULL_DETAIL_revD.step"
```

Основной master имеет `731 074 273` bytes. LOD `4 188 208` bytes остаётся
быстрым обзорным файлом для слабых машин и не заменяет master.

## Граница выпуска

Geometric QA не подтверждает тягу, stall current, качество обвязки/заклейки,
camera skew и промышленную безопасность. До физического изготовления
обязательны купоны посадок, выбор точных SKU и DOE критических узлов C/D.

Полный каталог занимает около 4.9 GiB; STEP больше 100 MiB должны передаваться
через Git LFS или отдельный release artifact.
