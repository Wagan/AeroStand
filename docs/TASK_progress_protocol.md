# TASK: Реализация протокола связи с платформой Прогресс (фаза 1)

**Проект:** AeroStand  
**Автор:** Vagan Sarukhanov  
**Дата:** 2026-12-03

## Основание

Протокол обмена между Worker-агентом платформы Прогресс и контроллером стенда AeroStand описан в документе `docs/PROTOCOL_AEROSTAND_PROGRESS_v1.md` (положить в docs/ вместе с этим TASK). Worker — ведущий, стенд — ведомый. Все команды текстовые ASCII через USB CDC.

## Что реализовать

### 1. Команда `VERSION`

```
→ VERSION
← AEROSTAND 1.0.0
```

Возвращает имя и версию прошивки. Определить константы в отдельном месте (например, `version.h` или в `main.h`):

```c
#define AEROSTAND_NAME    "AEROSTAND"
#define AEROSTAND_VERSION "1.0.0"
```

### 2. Команда `AXES`

```
→ AXES
← 3
```

Возвращает количество осей. Использовать существующую константу `STEPPER_COUNT` (или аналог из stepper.h).

### 3. Команда `SPROGRESS`

```
→ SPROGRESS
← RUNNING 3500 10000
← IDLE
← DONE
← ABORT <reason>
```

Состояние сценария. Нужно:
- В scenario.c/.h добавить getter-ы: `scenario_get_elapsed_ms()`, `scenario_get_total_ms()`, `scenario_get_state()` (возвращает enum: IDLE/RUNNING/DONE/ABORT)
- Если сценарий не запускался — `IDLE`
- Если завершился — `DONE`
- Если прервался — `ABORT <reason>` (reason из существующего механизма SCENARIO ABORT)

### 4. Команда `SPOS`

```
→ SPOS
← 12.5 -3.2 0.0
```

Текущие углы всех осей в градусах, через пробел. Использовать `stepper_get_angle(axis)` для каждой оси. Формат: `fmt_float()` с одним знаком после запятой.

### 5. Команда `GYRO`

```
→ GYRO
← ERR NO_GYRO
```

**Пока заглушка.** Гироскоп L3GD20 (SPI5) не инициализирован. Просто возвращать `ERR NO_GYRO`. Реализация чтения гироскопа — отдельный TASK.

### 6. Расширение `ZERO ALL`

Сейчас ZERO принимает только номер оси (0, 1, 2). Добавить поддержку `ZERO ALL` — обнуляет позицию всех осей. По аналогии с тем, как ENABLE/DISABLE уже поддерживают ALL.

### 7. Исправление в README

Заменить `MP8825` → `DRV8825` везде, где встречается. Драйвер — DRV8825 (Texas Instruments).

## Где менять

- `cmd_parser.c` — добавить обработку новых команд (VERSION, AXES, SPROGRESS, SPOS, GYRO) и расширить ZERO для ALL
- `cmd_parser.h` — если нужны новые объявления
- `scenario.c` / `scenario.h` — добавить getter-ы состояния и времени сценария
- `version.h` (новый файл) или `main.h` — константы имени и версии
- `README.md` — MP8825 → DRV8825, добавить описание новых команд

## Что НЕ делать

- НЕ инициализировать гироскоп L3GD20 — только заглушка ERR NO_GYRO
- НЕ реализовывать фазу 2 (SLOAD, RECORD)
- НЕ менять существующие команды T1–T5 (кроме ZERO ALL)

## Результат

Чистая сборка Debug (0 errors, 0 warnings). Коммит с `docs/PROTOCOL_AEROSTAND_PROGRESS_v1.md` и этим TASK.
