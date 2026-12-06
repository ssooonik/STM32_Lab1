# Апаратні компоненти

## STM32 NUCLEO-C031C6

- Мікроконтролер: STM32C031C6.
- Архітектура: ARM Cortex-M0+.
- Тактова частота: 48 МГц.
- Flash: 32 КБ.
- SRAM: 12 КБ.
- Логічна напруга: 3,3 В.

## Потенціометр

- Інтерфейс: ADC.
- Сигнальний пін: PA0 (A0).
- Живлення: 3,3 В.
- Розрядність ADC: 12 біт.
- Діапазон: 0–4095.

## Кнопка

- Інтерфейс: GPIO/EXTI.
- Пін: PC13.
- Активний рівень: LOW.
- Програмний антибрязкіт: 200 мс.

## Світлодіод

- Інтерфейс: PWM.
- Пін: PA6.
- Таймер: TIM3, канал 1.
- Резистор: 220 Ом.
- Частота: 1 кГц.
- Prescaler: 47.
- ARR: 999.
- CCR1: 0–1000.

## UART

- USART2.
- TX: PA2.
- RX: PA3.
- Швидкість: 115200 бод.
- Формат: 8N1.

## Логічний аналізатор

- D0: PA6, PWM.
- D1: PC13, кнопка.
- Формат запису: VCD.
- Одиниця часу: 1 нс.

## Документація

- https://www.st.com/en/microcontrollers-microprocessors/stm32c031c6.html
- https://docs.wokwi.com/parts/wokwi-potentiometer
- https://docs.wokwi.com/parts/wokwi-pushbutton
- https://docs.wokwi.com/parts/wokwi-led
- https://docs.wokwi.com/parts/wokwi-logic-analyzer

Характеристики віртуальних компонентів наведені
для використаної конфігурації симуляції.
Фізичне споживання струму не вимірювалося.
