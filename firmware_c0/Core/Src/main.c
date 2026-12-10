/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include <stdio.h>
#include <string.h>
#include "../../App/light_logic.h"
#include "../../Platform/light_adc.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

COM_InitTypeDef BspCOMInit;
__IO uint32_t BspButtonState = BUTTON_RELEASED;
ADC_HandleTypeDef hadc1;

I2C_HandleTypeDef hi2c1;

/* USER CODE BEGIN PV */
static uint32_t last_tick = 0;
static uint32_t ticks = 0;
static uint32_t adc = 0;
static uint8_t mode = 0;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_ADC1_Init(void);
static void MX_I2C1_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

static TIM_HandleTypeDef htim3;
/* TIM14 at 10 kHz: 100 us resolution, extended by sampling in loop. */
static uint16_t prev_counter;
static uint32_t clock_us;
static uint32_t last_hal_ms;
static uint32_t timer_corrections;
static uint32_t invalid_samples;

static uint32_t now_us(void) {
    uint32_t irq = __get_PRIMASK();
    __disable_irq();

    uint32_t ms = HAL_GetTick();
    uint16_t n = (uint16_t)TIM14->CNT;

    uint32_t delta =
        (uint32_t)(uint16_t)(n-prev_counter)*100u;

    uint32_t expected = (ms-last_hal_ms)*1000u;

    if (delta > expected + 2000u ||
        expected > delta + 2000u) {
        delta = expected;
        timer_corrections++;
    }

    clock_us += delta;
    prev_counter = n;
    last_hal_ms = ms;

    uint32_t result = clock_us;
    __set_PRIMASK(irq);
    return result;
}

static void perf_init(void) {
    __HAL_RCC_TIM14_CLK_ENABLE();
    TIM14->PSC=SystemCoreClock/10000u-1u; TIM14->ARR=65535;
    TIM14->EGR=TIM_EGR_UG; TIM14->CR1=TIM_CR1_CEN;
    prev_counter=(uint16_t)TIM14->CNT;
    last_hal_ms=HAL_GetTick();
    GPIO_InitTypeDef g={0}; g.Pin=GPIO_PIN_5; g.Mode=GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOB,&g);
}
typedef struct { uint32_t n,min,max; uint64_t sum; } stat_t;
static stat_t st[6];
static const char *names[]={"adc","button","uart","loop","latency","adc_interval"};
static void add(unsigned i,uint32_t v) {
    stat_t *a=&st[i]; if(!a->n || v<a->min)a->min=v;
    if(v>a->max) a->max=v;
    a->n++;
    a->sum+=v;
}
static volatile uint32_t dropped;
static QueueHandle_t buttonQueue;
static volatile uint32_t last_isr_us;
static volatile uint32_t bounce_filtered;
static volatile uint8_t isr_seen;
static volatile uint8_t ready;
static uint32_t missed, busy, start_us, last_adc, last_btn, last_long;
static uint32_t rejected, accepted, rx_overrun, adc_errors;
static uint8_t scenario=1, seen_btn;
static uint32_t long_bytes=1024;
static char payload[1024];
extern uint32_t _estack, _Min_Stack_Size;
static void stack_paint(void) {
    volatile uint32_t *p=(uint32_t*)((uintptr_t)&_estack-(uintptr_t)&_Min_Stack_Size);
    uintptr_t sp=__get_MSP();
    while((uintptr_t)p+64u<sp)*p++=0xDEADBEEFu;
}
static unsigned stack_used(void) {
    volatile uint32_t *p=(uint32_t*)((uintptr_t)&_estack-(uintptr_t)&_Min_Stack_Size);
    while(p<&_estack && *p==0xDEADBEEFu)p++;
    return (unsigned)((uintptr_t)&_estack-(uintptr_t)p);
}
static void reset_stats(void) {
    memset(st,0,sizeof st); missed=busy=accepted=rejected=rx_overrun=adc_errors=0;
    uint32_t irq=__get_PRIMASK(); __disable_irq(); dropped=0; bounce_filtered=0; __set_PRIMASK(irq);
    start_us=now_us(); last_adc=start_us; last_long=start_us;
}
static void report(void) {
    uint32_t elapsed=now_us()-start_us;
    printf("SUMMARY S=%u elapsed_us=%lu busy_us=%lu missed=%lu accepted=%lu rejected=%lu dropped=%lu rx_overrun=%lu adc_errors=%lu stack=%u\r\n",scenario,(unsigned long)elapsed,(unsigned long)busy,(unsigned long)missed,(unsigned long)accepted,(unsigned long)rejected,(unsigned long)dropped,(unsigned long)rx_overrun,(unsigned long)adc_errors,stack_used());
    for(unsigned i=0;i<6;i++) if(st[i].n) printf("STAT name=%s n=%lu min_us=%lu avg_us=%lu max_us=%lu\r\n",names[i],(unsigned long)st[i].n,(unsigned long)st[i].min,(unsigned long)(st[i].sum/st[i].n),(unsigned long)st[i].max);
}


static void light_pwm_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_TIM3_CLK_ENABLE();

    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_6;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF1_TIM3;
    HAL_GPIO_Init(GPIOA, &gpio);

    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 47;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = 999;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload =
        TIM_AUTORELOAD_PRELOAD_DISABLE;

    if (HAL_TIM_PWM_Init(&htim3) != HAL_OK)
        Error_Handler();

    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 500;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;

    if (HAL_TIM_PWM_ConfigChannel(
        &htim3, &oc, TIM_CHANNEL_1) != HAL_OK)
        Error_Handler();

    if (HAL_TIM_PWM_Start(
        &htim3, TIM_CHANNEL_1) != HAL_OK)
        Error_Handler();
}


/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */


static TaskHandle_t adcTaskHandle;
static TaskHandle_t buttonTaskHandle;
static TaskHandle_t commandTaskHandle;
static TaskHandle_t uartTaskHandle;

static volatile uint8_t report_requested;
static volatile uint8_t reset_requested;
static volatile uint8_t auto_done;

static void ButtonTask(void *argument)
{
    (void)argument;
    ready = 1;

    for (;;) {
        uint32_t ev;
        BaseType_t got = xQueueReceive(
            buttonQueue, &ev, pdMS_TO_TICKS(10));

        if (got) {
            uint32_t t = now_us();

            taskENTER_CRITICAL();

            if (!seen_btn ||
                light_button_ready(HAL_GetTick(), last_btn)) {

                seen_btn = 1;
                last_btn = HAL_GetTick();
                accepted++;

                GPIOB->BSRR = GPIO_PIN_5;
                add(4, t - ev);

                mode = !mode;

                __HAL_TIM_SET_COMPARE(
                    &htim3, TIM_CHANNEL_1,
                    light_duty(adc, mode));

                if (mode)
                    BSP_LED_On(LED_GREEN);
                else
                    BSP_LED_Off(LED_GREEN);

                GPIOB->BSRR =
                    (uint32_t)GPIO_PIN_5 << 16;

            } else {
                rejected++;
            }

            uint32_t n = now_us() - t;
            add(1, n);
            busy += n;

            taskEXIT_CRITICAL();
        }


    }
}

static void ADCTask(void *argument)
{
    (void)argument;
    TickType_t wake = xTaskGetTickCount();

    for (;;) {
        vTaskDelayUntil(&wake, pdMS_TO_TICKS(20));

        uint32_t t = now_us();
        uint32_t value;
        int ok = light_adc_read(&hadc1, &value);

        taskENTER_CRITICAL();

        uint32_t dt = t - last_adc;
        add(5, dt);

        if (dt >= 40000u)
            missed += dt / 20000u - 1u;

        last_adc = t;

        if (ok) {
            adc = value;

            __HAL_TIM_SET_COMPARE(
                &htim3, TIM_CHANNEL_1,
                light_duty(adc, mode));
        } else {
            adc_errors++;
        }

        uint32_t n = now_us() - t;

        if (n > 0x7FFFFFFFu) {
            invalid_samples++;
        } else {
            add(0, n);
            busy += n;
        }

        taskEXIT_CRITICAL();
    }
}

static void CommandTask(void *argument)
{
    (void)argument;

    for (;;) {
        uint32_t t = now_us();

        if (USART2->ISR & USART_ISR_ORE) {
            rx_overrun++;
            USART2->ICR = USART_ICR_ORECF;
        }

        while (USART2->ISR & USART_ISR_RXNE_RXFNE) {
            char c = (char)USART2->RDR;

            if (c >= '1' && c <= '3') {
                reset_requested = (uint8_t)(c - '0');
            } else if (c == 'p') {
                report_requested = 1;
            } else if (c == '-' && long_bytes > 128) {
                long_bytes /= 2;
            } else if (c == '+' && long_bytes < 1024) {
                long_bytes *= 2;
            }
        }

        taskENTER_CRITICAL();
        add(3, now_us() - t);
        taskEXIT_CRITICAL();

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

static void UARTTask(void *argument)
{
    (void)argument;

    for (;;) {
        uint32_t t = now_us();

        if (reset_requested) {
            taskENTER_CRITICAL();
            scenario = reset_requested;
            reset_requested = 0;
            reset_stats();
            taskEXIT_CRITICAL();

            printf("SCENARIO %u\r\n", scenario);
        }

        if (HAL_GetTick() - last_tick >= 1000u) {
            last_tick = HAL_GetTick();

            uint32_t a = adc;
            uint8_t m = mode;

            printf("Tick: %lu | Mode: %s | ADC: %lu | PWM: %lu%%\r\n",
                (unsigned long)++ticks,
                m ? "MANUAL" : "AUTO",
                (unsigned long)a,
                (unsigned long)(light_duty(a,m)/10));

            uint32_t n = now_us() - t;

            taskENTER_CRITICAL();
            add(2, n);
            busy += n;
            taskEXIT_CRITICAL();
        }

        t = now_us();

        if (scenario == 3 && t - last_long >= 500000u) {
            last_long = t;

            HAL_UART_Transmit(
                &hcom_uart[COM1],
                (uint8_t*)payload,
                long_bytes, 200);

            uint32_t n = now_us() - t;

            taskENTER_CRITICAL();
            add(2, n);
            busy += n;
            taskEXIT_CRITICAL();
        }

        static uint32_t last_report = 0;

        if (HAL_GetTick() - last_report >= 10000u) {
            last_report = HAL_GetTick();
            report_requested = 1;
        }

        if (report_requested) {
            report_requested = 0;
            report();

            printf("QUEUE|waiting=%lu|free=%lu|bounce=%lu|lost=%lu\r\n",
                (unsigned long)uxQueueMessagesWaiting(buttonQueue),
                (unsigned long)uxQueueSpacesAvailable(buttonQueue),
                (unsigned long)bounce_filtered,
                (unsigned long)dropped);

            printf("INVALID_SAMPLES=%lu\r\n", (unsigned long)invalid_samples);
            printf("TIMER|corrections=%lu\r\n", (unsigned long)timer_corrections);
            printf("RTOS|heap_free=%lu|min_heap=%lu\r\n",
                (unsigned long)xPortGetFreeHeapSize(),
                (unsigned long)xPortGetMinimumEverFreeHeapSize());

            printf("STACK_FREE_BYTES|ADC=%lu|Button=%lu|Command=%lu|UART=%lu\r\n",
                (unsigned long)uxTaskGetStackHighWaterMark(adcTaskHandle)*4,
                (unsigned long)uxTaskGetStackHighWaterMark(buttonTaskHandle)*4,
                (unsigned long)uxTaskGetStackHighWaterMark(commandTaskHandle)*4,
                (unsigned long)uxTaskGetStackHighWaterMark(uartTaskHandle)*4);
        }

        if (!auto_done && now_us()-start_us >= 60000000u) {
            report();

            if (scenario < 3) {
                taskENTER_CRITICAL();
                scenario++;
                reset_stats();
                taskEXIT_CRITICAL();

                printf("\r\n=== START S%u ===\r\n", scenario);
            } else {
                auto_done = 1;
                scenario = 1;
                taskENTER_CRITICAL();
                reset_stats();
                taskEXIT_CRITICAL();
                printf("\r\n=== ALL TESTS COMPLETE ===\r\n");
            }
        }

        vTaskDelay(pdMS_TO_TICKS(1));
    }
}

void vApplicationMallocFailedHook(void)
{
    Error_Handler();
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *name)
{
    (void)task;
    (void)name;
    Error_Handler();
}


int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  stack_paint();
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_ADC1_Init();
  /* I2C disabled */
  /* USER CODE BEGIN 2 */

  /* USER CODE END 2 */

  /* Initialize leds */
  BSP_LED_Init(LED_GREEN);

  /* Initialize USER push-button, will be used to trigger an interrupt each time it's pressed.*/
  BSP_PB_Init(BUTTON_USER, BUTTON_MODE_EXTI);

  /* Initialize COM1 port (115200, 8 bits (7-bit data + 1 stop bit), no parity */
  BspCOMInit.BaudRate   = 115200;
  BspCOMInit.WordLength = COM_WORDLENGTH_8B;
  BspCOMInit.StopBits   = COM_STOPBITS_1;
  BspCOMInit.Parity     = COM_PARITY_NONE;
  BspCOMInit.HwFlowCtl  = COM_HWCONTROL_NONE;
  if (BSP_COM_Init(COM1, &BspCOMInit) != BSP_ERROR_NONE)
  {
    Error_Handler();
  }

  /* USER CODE BEGIN BSP */
  light_pwm_init();
  light_adc_init();


  BSP_LED_Off(LED_GREEN);
  printf("\r\nHello from STM32\r\n");
  printf("Smart Light Monitor v2.0\r\n");
  printf("Mode: AUTO\r\n");
  printf("SELFTEST|ADC=%s|PWM=STARTED|UART=OK|BUTTON=READY\r\n", light_adc_read(&hadc1, &adc) ? "OK" : "FAIL");
  perf_init(); ready=0; memset(payload,'X',sizeof payload); payload[sizeof payload-1]='\n';
  reset_stats(); last_tick = HAL_GetTick();
  printf("LAB4: 1/2/3 scenario, p stats, +/- load\r\n");

/* USER CODE END BSP */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  printf("LAB4: FreeRTOS V11.1.0\r\n");

  buttonQueue = xQueueCreate(32, sizeof(uint32_t));

  if (buttonQueue == NULL)
      Error_Handler();

  if (xTaskCreate(ButtonTask, "Button", 96, NULL, 4, &buttonTaskHandle) != pdPASS ||
      xTaskCreate(ADCTask, "ADC", 96, NULL, 3, &adcTaskHandle) != pdPASS ||
      xTaskCreate(CommandTask, "Command", 96, NULL, 2, &commandTaskHandle) != pdPASS ||
      xTaskCreate(UARTTask, "UART", 320, NULL, 1, &uartTaskHandle) != pdPASS)
      Error_Handler();

  vTaskStartScheduler();
  Error_Handler();
  
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  __HAL_FLASH_SET_LATENCY(FLASH_LATENCY_1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSIDiv = RCC_HSI_DIV1;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_1) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief ADC1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_ADC1_Init(void)
{

  /* USER CODE BEGIN ADC1_Init 0 */

  /* USER CODE END ADC1_Init 0 */

  ADC_ChannelConfTypeDef sConfig = {0};

  /* USER CODE BEGIN ADC1_Init 1 */

  /* USER CODE END ADC1_Init 1 */

  /** Configure the global features of the ADC (Clock, Resolution, Data Alignment and number of conversion)
  */
  hadc1.Instance = ADC1;
  hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV2;
  hadc1.Init.Resolution = ADC_RESOLUTION_12B;
  hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
  hadc1.Init.ScanConvMode = ADC_SCAN_SEQ_FIXED;
  hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
  hadc1.Init.LowPowerAutoWait = DISABLE;
  hadc1.Init.LowPowerAutoPowerOff = DISABLE;
  hadc1.Init.ContinuousConvMode = DISABLE;
  hadc1.Init.NbrOfConversion = 1;
  hadc1.Init.DiscontinuousConvMode = DISABLE;
  hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
  hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
  hadc1.Init.DMAContinuousRequests = DISABLE;
  hadc1.Init.Overrun = ADC_OVR_DATA_PRESERVED;
  hadc1.Init.SamplingTimeCommon1 = ADC_SAMPLETIME_1CYCLE_5;
  hadc1.Init.OversamplingMode = DISABLE;
  hadc1.Init.TriggerFrequencyMode = ADC_TRIGGER_FREQ_HIGH;
  if (HAL_ADC_Init(&hadc1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Regular Channel
  */
  sConfig.Channel = ADC_CHANNEL_0;
  sConfig.Rank = ADC_RANK_CHANNEL_NUMBER;
  if (HAL_ADC_ConfigChannel(&hadc1, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN ADC1_Init 2 */

  /* USER CODE END ADC1_Init 2 */

}

/**
  * @brief I2C1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C1_Init(void)
{

  /* USER CODE BEGIN I2C1_Init 0 */

  /* USER CODE END I2C1_Init 0 */

  /* USER CODE BEGIN I2C1_Init 1 */

  /* USER CODE END I2C1_Init 1 */
  hi2c1.Instance = I2C1;
  hi2c1.Init.Timing = 0x10805D88;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.OwnAddress2Masks = I2C_OA2_NOMASK;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Analogue filter
  */
  if (HAL_I2CEx_ConfigAnalogFilter(&hi2c1, I2C_ANALOGFILTER_ENABLE) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure Digital filter
  */
  if (HAL_I2CEx_ConfigDigitalFilter(&hi2c1, 0) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
  /* USER CODE BEGIN MX_GPIO_Init_1 */

  /* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOF_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  BSP Push Button callback
  * @param  Button Specifies the pressed button
  * @retval None
  */
void BSP_PB_Callback(Button_TypeDef Button)
{
  if (Button == BUTTON_USER)
  {
    if (ready && buttonQueue) {
      uint32_t stamp = now_us();

      if (isr_seen && stamp - last_isr_us < 20000u) {
          bounce_filtered++;
          return;
      }

      isr_seen = 1;
      last_isr_us = stamp;

      BaseType_t wake = pdFALSE;

      if (xQueueSendFromISR(
          buttonQueue, &stamp, &wake) != pdPASS) {
          dropped++;
      }

      portYIELD_FROM_ISR(wake);
    }
  }
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
  /* User can add his own implementation to report the HAL error return state */
  __disable_irq();
  while (1)
  {
  }
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */


/* LAB5 FREERTOS HOOKS */

void vApplicationGetIdleTaskMemory(
    StaticTask_t **ppxIdleTaskTCBBuffer,
    StackType_t **ppxIdleTaskStackBuffer,
    uint32_t *pulIdleTaskStackSize)
{
    static StaticTask_t idleTCB;
    static StackType_t idleStack[configMINIMAL_STACK_SIZE];

    *ppxIdleTaskTCBBuffer = &idleTCB;
    *ppxIdleTaskStackBuffer = idleStack;
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

void vApplicationTickHook(void)
{
    /* QP/C tick integration follows in Lab5. */
}
