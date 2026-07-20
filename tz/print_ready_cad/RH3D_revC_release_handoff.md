# RH3D RevC — release handoff

Дата выпуска: 2026-07-20  
Единицы STEP: мм  
Масштаб демонстратора: 1:10  
Целевой принтер: FDM 220×220×220 мм

## Основные файлы

- полная система с модульным основанием и крепежом:
  `generated_revC/step/assemblies/RH3D-ASM-000_full_presort_system_revC.step`;
- облегчённая система без 64 плиток основания:
  `generated_revC/step/assemblies/RH3D-ASM-000_full_pipeline_review_nobase_revC.step`;
- печатный и покупной BOM:
  `generated_revC/bom/RH3D_print_bom_revC.csv`;
- параметрический manifest:
  `generated_revC/bom/RH3D_manifest_revC.json`;
- машинный протокол:
  `generated_revC/validation/RH3D_validation_report_revC.md`.

## Открытие в Shapr3D

Сначала рекомендуется импортировать облегчённый файл:

```bash
open -a "Shapr3D" \
  "/Users/rammls/Projects/Robozonhack/tz/print_ready_cad/generated_revC/step/assemblies/RH3D-ASM-000_full_pipeline_review_nobase_revC.step"
```

Полная модель:

```bash
open -a "Shapr3D" \
  "/Users/rammls/Projects/Robozonhack/tz/print_ready_cad/generated_revC/step/assemblies/RH3D-ASM-000_full_presort_system_revC.step"
```

После импорта проверить единицы `mm`, общий bbox `1600×1600×187 мм`, datum
верхней плоскости основания `Z=0` и рабочую плоскость лент `Z=82 мм`.

## CAD Viewer

- обзор без основания:
  `http://127.0.0.1:4178/?dir=/Users/rammls/Projects/Robozonhack/tz/print_ready_cad/generated_revC/step/assemblies&file=RH3D-ASM-000_full_pipeline_review_nobase_revC.step`;
- полная система:
  `http://127.0.0.1:4178/?dir=/Users/rammls/Projects/Robozonhack/tz/print_ready_cad/generated_revC/step/assemblies&file=RH3D-ASM-000_full_presort_system_revC.step`.

## Выпускные показатели

- 149 уникальных печатных типов;
- 403 печатных экземпляра;
- 149 STEP деталей и 149 STL;
- 18 STEP сборок;
- 21 покупная BOM-позиция;
- 506 проверок генератора;
- 18/18 сборочных STEP повторно импортированы, все `valid=true`;
  суммарно проверено 10 964 solids;
- 14 приводных конвейерных секций;
- 28 печатных барабанов, 28 отдельных валов Ø4 и 56 подшипников 624ZZ;
- 64 плитки основания, 112 соединителей, 224 стыковых M4x12;
- 86 M4 и 40 M3 модульных анкеров;
- 0 пересечений кассет на sampled sweep C/D;
- каждый печатный STEP — один valid solid;
- каждый STL — один watertight компонент без вырожденных граней;
- максимальный bbox печатного типа 210,002 мм, меньше лимита 220 мм.
- повторный импорт полного 88‑МБ STEP: 1 936 solids, `is_valid=true`,
  bbox `1600×1600×187 мм`;
- повторный импорт обзорного 69‑МБ STEP: 1 186 solids, `is_valid=true`,
  bbox `1499,912×1455×181 мм`.

## Контрольные суммы

```text
487e020a23d08f3c392af11aab22f22986a4f378e85f94709ae68efcc43a230b  RH3D-ASM-000_full_presort_system_revC.step
df30017ee1f9414ccb2e49220b507fcf5d438ae8b0d92cab55792d231964652b  RH3D-ASM-000_full_pipeline_review_nobase_revC.step
058971aad7ddee326ea3ea28e640c68f3cbb9b05a9c4e803df461ce1b0a23133  ТЗ_на_разработку_3D_модели_Robozonhack.docx
1b04467c7c4236d159ddc3457082b873150eb157fd4b08a8ee0880bc0a17266b  ТЗ_на_разработку_3D_модели_Robozonhack.pdf
```

## Граница готовности

RevC является геометрически завершённым инженерным демонстратором в границах
доступного ТЗ. Внутренняя механика Track 2 не моделируется без customer
CAD/ICD. Мотор-редукторы, ремни и MG996R остаются параметрическими envelopes
до выбора точных SKU. Перед серийной печатью обязательны калибровочный купон,
слайсерная проверка, torque/friction/100-cycle test и испытание на 1 м/с.
