# attiny13a_library

Набор макросов и функций для проектов на ATtiny13A. С их помощью можно настроить GPIO, прерывания, watchdog, Timer0 и АЦП, прочитать данные из Flash и передать цвет светодиодам WS2812B.

- [attiny13a_def.h](attiny13a_def.h) — работа с регистрами и чтение из `PROGMEM`.
- [attiny13a_9600khz_ws2812b.h](attiny13a_9600khz_ws2812b.h) — передача байта на WS2812B при частоте ядра 9,6 МГц.
- [Makefile](Makefile) — сборка проекта и прошивка через USBasp.

## Подключение

В корне своего Git-репозитория добавьте библиотеку как сабмодуль и создайте ссылку на общий Makefile.

```sh
git submodule add https://github.com/bakineugene/attiny13a_library.git lib
ln -s lib/Makefile Makefile
```

Если в проекте уже есть свой Makefile, можно оставить его и собирать примеры командой `make -f lib/Makefile build`. После клонирования проекта с подключённой библиотекой выполните `git submodule update --init`.

Для сборки нужны GNU Make, AVR GCC с поддержкой C++, avr-libc и AVR Binutils. Общий Makefile компилирует **`main.c` как C++** с помощью `avr-g++`. Целевой МК — `attiny13a`, оптимизация — `-Og`, `F_CPU=9600000UL`.

**Проверьте реальную частоту ядра.** Значение `F_CPU` сообщает частоту компилятору. Источник тактирования и делитель микроконтроллера настраиваются отдельно. Это особенно важно для WS2812B.

## Первый пример — ШИМ на PB0

Сохраните код в `main.c` рядом с каталогом `lib/`. Timer0 выдаёт на PB0 (OC0A) сигнал с заполнением 50 %. При частоте ядра 9,6 МГц частота ШИМ составит примерно 586 Гц (9 600 000 / 64 / 256).

```cpp
#include <avr/io.h>
#include <avr/pgmspace.h>
#include "lib/attiny13a_def.h"

int main(void) {
    PORTB_SET_OUTPUT(PB0);
    TIMER_0_TOP_A_VALUE(127);
    TIMER_0_FAST_PWM_MODE_CLEAR_SET();
    TIMER_0_FAST_PWM_TOP_MODE_ENABLE();
    TIMER_0_64_PRESCALE();

    while (1) {}
}
```

```sh
make build
avr-size -C --mcu=attiny13a build/main.elf
```

В каталоге `build/` появятся `main.elf`, образ Flash `main.hex` и образ EEPROM `main.eep`. Если в программе нет данных в секции `.eeprom`, образ EEPROM не содержит данных для записи.

## Возможности

Макросы работают с регистрами напрямую. Многие из них устанавливают биты через `|=`. Примеры ниже рассчитаны на начальное состояние регистров после сброса. Для каждого примера нужен отдельный `main.c`.

### GPIO и прерывания по изменению уровня

| Задача | Пример |
|---|---|
| Настроить PB3 как выход | `PORTB_SET_OUTPUT(PB3)` |
| Установить высокий уровень или переключить выход | `PORTB_SET_HIGH(PB3)`, `PORTB_TOGGLE(PB3)` |
| Настроить PB4 как вход с подтяжкой | `PORTB_SET_INPUT(PB4)`, затем `PORTB_SET_HIGH(PB4)` |
| Проверить уровень входа | `if (PINB_IS_HIGH(PB4))` |
| Добавить PB4 в маску прерываний | `PCINT0_ENABLE_PIN(PCINT4)` |
| Сбросить ожидающий флаг PCIF | `PCINT0_CLEANUP()` |
| Разрешить или запретить прерывания группы | `PCINT0_ENABLE()`, `PCINT0_DISABLE()` |

Все выбранные входы используют один обработчик `ISR(PCINT0_vect)`. Срабатывание возможно при обоих фронтах. Для кнопки с подтяжкой к питанию и замыканием на землю нажатому состоянию соответствует низкий уровень. Для работы прерываний подключите `<avr/interrupt.h>` и вызовите `sei()` после настройки.

### Watchdog как периодический таймер

В этом примере watchdog вызывает прерывание примерно каждые 250 мс. В обработчике меняется уровень на PB3. Полный период мигания — около 500 мс.

```cpp
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <avr/interrupt.h>
#include <avr/wdt.h>
#include "lib/attiny13a_def.h"

ISR(WDT_vect) {
    PORTB_TOGGLE(PB3);
}

int main(void) {
    MCUSR &= ~(1 << WDRF);
    wdt_disable();
    PORTB_SET_OUTPUT(PB3);

    WDT_PREPARE_CHANGE();
    WDT_ENABLE_INTERRUPT_250();
    sei();

    while (1) {}
}
```

У макросов `WDT_ENABLE_INTERRUPT_…()` суффикс задаёт номинальный интервал в миллисекундах. Доступны `16`, `32`, `64`, `125`, `250`, `500`, `1000`, `2000`, `4000` и `8000`.

- Для режима прерываний фьюз `WDTON` должен быть незапрограммирован.
- `WDT_PREPARE_CHANGE()` устанавливает `WDCE` и `WDE`. Следующая запись в `WDTCR` должна произойти в течение четырёх тактов. Выполняйте обе операции подряд с запрещёнными прерываниями. При смене компилятора или оптимизации проверяйте результат через `avr-objdump -d build/main.elf`.
- `WDT_DISABLE()` только записывает ноль в `WDTCR`. Если установлен `WDE`, для отключения нужна защищённая последовательность. В примере её выполняет `wdt_disable()` из avr-libc.

### Timer0

| Задача | Макросы |
|---|---|
| Записать значение в OCR0A | `TIMER_0_TOP_A_VALUE(value)` |
| Включить CTC | `TIMER_0_CTC_MODE_ENABLE()` |
| Переключать OC0A при совпадении | `TIMER_0_NMODE_TOGGLE_OC0A()` |
| Включить Fast PWM | `TIMER_0_FAST_PWM_TOP_MODE_ENABLE()` |
| Выбрать тактирование | `TIMER_0_NO_PRESCALE()`, `TIMER_0_8_PRESCALE()`, `TIMER_0_64_PRESCALE()`, `TIMER_0_256_PRESCALE()`, `TIMER_0_1024_PRESCALE()` |
| Считать внешние импульсы на T0 | `TIMER_0_EXTERNAL_FALLING()`, `TIMER_0_EXTERNAL_RISING()` |
| Разрешить прерывание | `TIMER_0_INTERRUPT_ENABLE(type)`, где `type` — `OCIE0A`, `OCIE0B` или `TOIE0` |

В первом примере Fast PWM считает до `0xFF`, а `OCR0A` задаёт момент переключения выхода. В режиме CTC тот же регистр задаёт верхнюю границу счёта. Макросы выбора тактирования перезаписывают весь `TCCR0B`, включая бит `WGM02`.

Сейчас `TIMER_0_FAST_PWM_MODE_CLEAR_SET()` и `TIMER_0_FAST_PWM_MODE_SET_CLEAR()` оба устанавливают только `COM0A1`. При начальном `COM0A0 = 0` оба варианта включают неинвертирующий выход.

### АЦП

Для выбора входа есть `ADC_SELECT_PB2()`, `ADC_SELECT_PB3()`, `ADC_SELECT_PB4()` и `ADC_SELECT_PB5()`. При переключении каналов сначала очистите биты `MUX1` и `MUX0` в `ADMUX`. Например, `ADC_SELECT_PB5()` выполняет `ADMUX |= 0` и сам по себе не сбрасывает предыдущий выбор.

Пример считывает старшие восемь бит результата с PB4 (ADC2). `ADC_8BIT_MODE()` включает выравнивание результата влево, поэтому достаточно прочитать `ADCH`.

```cpp
#include <avr/io.h>
#include <avr/pgmspace.h>
#include "lib/attiny13a_def.h"

int main(void) {
    ADC_SELECT_PB4();
    ADC_8BIT_MODE();
    ADC_PRESCALER_64();
    ADC_ENABLE();

    while (1) {
        ADC_START();
        while (ADC_IS_RUNNING()) {}
        uint8_t sample = ADCH;
        (void)sample;
    }
}
```

Также доступны делитель `ADC_PRESCALER_128()` и прерывание по завершении преобразования — `ADC_ENABLE_INTERRUPT()` с обработчиком `ISR(ADC_vect)`.

### Чтение из Flash

`pgm_read_block(source, destination, len)` копирует `len` байт из `PROGMEM` в оперативную память. Длина передаётся как `uint8_t`. В [проекте гирлянды](https://github.com/bakineugene/attiny13a_new_years_lights) так читается описание выбранного режима.

### WS2812B на 9,6 МГц

`write<PB3>(value)` отправляет один байт старшим битом вперёд. Для одного RGB-светодиода отправьте три байта в порядке GRB. Для цепочки повторите три вызова для каждого светодиода и сделайте паузу после всего кадра.

```cpp
#include <avr/io.h>
#include <avr/pgmspace.h>
#include <avr/interrupt.h>
#include <util/delay.h>
#include "lib/attiny13a_def.h"
#include "lib/attiny13a_9600khz_ws2812b.h"

int main(void) {
    PORTB_SET_OUTPUT(PB3);
    while (1) {
        write<PB3>(0);   // G
        write<PB3>(32);  // R
        write<PB3>(0);   // B
        _delay_ms(10);
    }
}
```

На время передачи одного байта функция сохраняет `SREG`, запрещает прерывания и затем восстанавливает `SREG`. Длинный обработчик между байтами может прервать кадр. Код передачи основан на [tinyLED из проекта microLED](https://github.com/GyverLibs/microLED/blob/470f4f5a1aabb362cd584b7be62b6afc44fae37f/src/tinyLED.h). Отдельно подключать microLED для этого примера не требуется.

## Прошивка через USBasp

Для этих команд нужен `avrdude`. Перед записью проверьте параметры программатора и МК в [Makefile](Makefile).

| Команда | Действие |
|---|---|
| `make attiny-upload` | Собирает программу и записывает Flash |
| `make attiny-dump-eep` | Сохраняет содержимое EEPROM в `debug/dump.eep` |
| `make attiny-reset-eep` | Записывает в EEPROM содержимое `build/main.eep` |
| `make attiny-set-fuses` | Записывает фьюзы `lfuse=0x7A`, `hfuse=0xFF` |
| `make clean` | Удаляет каталог `build/` |

Если нужно сохранить настройки устройства, сначала сделайте дамп EEPROM. Запись фьюзов — отдельная операция. Перед её выполнением сверьте значения с конфигурацией платы и документацией на МК.

## Примеры и документация

- [ШИМ на ATtiny13A](https://github.com/bakineugene/attiny13a_pwm) — Timer0, АЦП, прерывания и индикация на WS2812B.
- [Новогодняя гирлянда](https://github.com/bakineugene/attiny13a_new_years_lights) — цветовые волны, кнопка и хранение режима в EEPROM.
- [Даташит ATtiny13A](https://ww1.microchip.com/downloads/en/devicedoc/attiny13a-data-sheet-ds40002307a.pdf). Для поиска по номеру документа используйте `ATtiny13A DS40002307A`.
