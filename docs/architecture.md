# Архітектура
Core/Src/main.c виконує ініціалізацію, цикл опитування, PWM, UART і обробку кнопки. Platform/light_adc.c обгортає HAL ADC та керує маркером PA7. App/light_logic.c реалізує незалежні перетворення ADC, duty та антидребезг. Drivers містить HAL, CMSIS, BSP. Окремого Devices немає: аналоговий вхід обслуговує Platform, цифрові драйвери відсутні.

```mermaid
flowchart TD
 Core --> App
 Core --> Platform
 Core --> Drivers
 Platform --> Drivers
 Drivers --> MCU
 Tests --> App
```

App не повинен включати HAL/Core/Platform. make check перевіряє прямі include за шаблоном; це не повний транзитивний аналіз. make test виконує хостові assert. CubeMX 6.19.0, STM32Cube FW_C0 1.4.1 (за .ioc), ARM GCC 15.3.1 локально, Clang 17. Версії CI-пакетів не зафіксовані. PA6/PA7 налаштовані вручну, .ioc не повністю синхронізований; повторна генерація може змінити конфігурацію. Docker-збірку підтверджено в GitHub Actions.
