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
#include "qpc.h"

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



enum { SAMPLE=Q_USER_SIG, VALUE, BUTTON, POLL, CMD, TX_TICK, FAIL, RECOVER };
typedef struct { QEvt super; uint32_t value; } Msg;
typedef struct { QActive super; QTimeEvt timer; uint32_t value; uint8_t mode; } AO;
static AO sensor, controller, console, tx;
static QEvtPtr qs[8], qc[16], qk[8], qt[16];
static StackType_t ss[192], sc[192], sk[128], stx[384];
static union { Msg msg; void *align; } pool[32];
static void send(AO *dest, unsigned sig, uint32_t value) {
    Msg *e = Q_NEW_X(Msg, 0U, sig);
    if(e) { e->value=value; QACTIVE_POST(&dest->super, &e->super, 0); }
    else dropped++;
}
static QState sensor_ok(AO *me,QEvt const *e);
static QState sensor_fault(AO *me,QEvt const *e);
static QState sensor_init(AO *me,QEvt const *e) {
    (void)e; QTimeEvt_armX(&me->timer,20,20); return Q_TRAN(sensor_ok);
}
static int sample(AO *me) {
    uint32_t t=now_us(), v=0, dt=t-last_adc; last_adc=t;
    int ok=light_adc_read(&hadc1,&v);
    taskENTER_CRITICAL(); add(5,dt); if(dt>=40000) missed+=dt/20000-1;
    add(0,now_us()-t); busy+=now_us()-t; if(!ok) adc_errors++; taskEXIT_CRITICAL();
    if(ok) { me->value=v; send(&controller,VALUE,v); } return ok;
}
static QState sensor_ok(AO *me,QEvt const *e) {
    switch(e->sig) { case SAMPLE: if(!sample(me)) {send(&tx,FAIL,0); return Q_TRAN(sensor_fault);} return Q_HANDLED(); default:return Q_SUPER(QHsm_top); }
}
static QState sensor_fault(AO *me,QEvt const *e) {
    switch(e->sig) {case SAMPLE: if(sample(me)){send(&tx,RECOVER,0);return Q_TRAN(sensor_ok);} return Q_HANDLED(); default:return Q_SUPER(QHsm_top);}
}
static QState ctl_parent(AO *me,QEvt const *e);
static QState ctl_auto(AO *me,QEvt const *e);
static QState ctl_manual(AO *me,QEvt const *e);
static void pwm(AO *me) { __HAL_TIM_SET_COMPARE(&htim3,TIM_CHANNEL_1,light_duty(me->value,me->mode)); }
static QState ctl_init(AO *me,QEvt const *e) {(void)e;return Q_TRAN(ctl_auto);}
static int button(AO *me,QEvt const *e) {
    (void)me; uint32_t t=now_us(); if(seen_btn && !light_button_ready(HAL_GetTick(),last_btn)){rejected++;return 0;}
    seen_btn=1;last_btn=HAL_GetTick();accepted++; GPIOB->BSRR=GPIO_PIN_5;
    add(4,t-((Msg const*)e)->value); add(1,now_us()-t); GPIOB->BSRR=(uint32_t)GPIO_PIN_5<<16;return 1;
}
static QState ctl_parent(AO *me,QEvt const *e) {
    switch(e->sig){case VALUE:me->value=((Msg const*)e)->value;pwm(me);send(&tx,VALUE,me->value|(uint32_t)me->mode<<16);return Q_HANDLED();default:return Q_SUPER(QHsm_top);}
}
static QState ctl_auto(AO *me,QEvt const *e){switch(e->sig){case Q_ENTRY_SIG:me->mode=0;BSP_LED_Off(LED_GREEN);pwm(me);return Q_HANDLED();case BUTTON:if(button(me,e))return Q_TRAN(ctl_manual);return Q_HANDLED();default:return Q_SUPER(ctl_parent);}}
static QState ctl_manual(AO *me,QEvt const *e){switch(e->sig){case Q_ENTRY_SIG:me->mode=1;BSP_LED_On(LED_GREEN);pwm(me);return Q_HANDLED();case BUTTON:if(button(me,e))return Q_TRAN(ctl_auto);return Q_HANDLED();default:return Q_SUPER(ctl_parent);}}
static QState console_idle(AO *me,QEvt const *e);
static QState console_read(AO *me,QEvt const *e);
static QState console_init(AO *me,QEvt const *e){(void)e;QTimeEvt_armX(&me->timer,1,1);return Q_TRAN(console_idle);}
static QState console_idle(AO *me,QEvt const *e){if(e->sig==POLL && (USART2->ISR & USART_ISR_RXNE_RXFNE)){send(me,CMD,USART2->RDR);return Q_TRAN(console_read);}return e->sig==POLL?Q_HANDLED():Q_SUPER(QHsm_top);}
static QState console_read(AO *me,QEvt const *e){if(e->sig==CMD){send(&tx,CMD,((Msg const*)e)->value);return Q_TRAN(console_idle);}return Q_SUPER(QHsm_top);}
static QState tx_idle(AO *me,QEvt const *e);
static QState tx_busy(AO *me,QEvt const *e);
static QState tx_parent(AO *me,QEvt const *e);
static uint32_t tx_pos,tx_start;
static QState tx_init(AO *me,QEvt const *e){(void)e;QTimeEvt_armX(&me->timer,50,50);return Q_TRAN(tx_idle);}
static void status(void){report();printf("TASKS|Sensor=%lu|Controller=%lu|Console=%lu|Transmitter=%lu\r\n",(unsigned long)uxTaskGetStackHighWaterMark(sensor.super.thread)*4,(unsigned long)uxTaskGetStackHighWaterMark(controller.super.thread)*4,(unsigned long)uxTaskGetStackHighWaterMark(console.super.thread)*4,(unsigned long)uxTaskGetStackHighWaterMark(tx.super.thread)*4);printf("QSTAT|pool_free=%u|pool_min=%u\r\n",QF_getPoolFree(1),QF_getPoolMin(1));}
static QState tx_parent(AO *me,QEvt const *e){switch(e->sig){case VALUE:me->value=((Msg const*)e)->value&65535;me->mode=((Msg const*)e)->value>>16;return Q_HANDLED();case CMD:{unsigned c=((Msg const*)e)->value;if(c>='1'&&c<='3'){scenario=c-'0';reset_stats();printf("SCENARIO %u\r\n",scenario);}else if(c=='p'||c=='T'||c=='Q')status();else if(c=='+'&&long_bytes<1024)long_bytes*=2;else if(c=='-'&&long_bytes>128)long_bytes/=2;return Q_HANDLED();}case FAIL:printf("SENSOR FAIL\r\n");return Q_HANDLED();case RECOVER:printf("SENSOR RECOVER\r\n");return Q_HANDLED();default:return Q_SUPER(QHsm_top);}}
static QState tx_idle(AO *me,QEvt const *e){static uint32_t lr; if(e->sig==TX_TICK){uint32_t t=now_us();if(HAL_GetTick()-last_tick>=1000){last_tick=HAL_GetTick();printf("Tick: %lu | Mode: %s | ADC: %lu | PWM: %lu%%\r\n",(unsigned long)++ticks,me->mode?"MANUAL":"AUTO",(unsigned long)me->value,(unsigned long)(light_duty(me->value,me->mode)/10));}if(HAL_GetTick()-lr>=10000){lr=HAL_GetTick();status();}if(t-start_us>=60000000){status();scenario=scenario%3+1;reset_stats();printf("=== START S%u ===\r\n",scenario);}if(scenario==3&&t-last_long>=500000){last_long=t;tx_pos=0;tx_start=t;return Q_TRAN(tx_busy);}return Q_HANDLED();}return Q_SUPER(tx_parent);}

static QState tx_busy(AO *me,QEvt const *e) {
    if (e->sig == TX_TICK) {
        unsigned count = 0;
        while (tx_pos < long_bytes && count < 128U) {
            if (USART2->ISR & USART_ISR_TXE_TXFNF) {
                USART2->TDR =
                    (tx_pos + 1 == long_bytes) ? '\n' : 'X';
                ++tx_pos;
                ++count;
            }
        }
        if (tx_pos >= long_bytes) {
            add(2, now_us() - tx_start);
            return Q_TRAN(tx_idle);
        }
        return Q_HANDLED();
    }
    return Q_SUPER(tx_parent);
}
void QF_onStartup(void) {ready=1;}
void QF_onCleanup(void) {}
void Q_onError(char const * const module,int_t const id){(void)module;(void)id;Error_Handler();for(;;){}}
void vApplicationGetIdleTaskMemory(StaticTask_t **t,StackType_t **s,uint32_t *n){static StaticTask_t idle;static StackType_t stack[configMINIMAL_STACK_SIZE];*t=&idle;*s=stack;*n=configMINIMAL_STACK_SIZE;}
void vApplicationTickHook(void){BaseType_t wake=pdFALSE;QTIMEEVT_TICK_FROM_ISR(0,&wake,0);portYIELD_FROM_ISR(wake);}
void vApplicationStackOverflowHook(TaskHandle_t task,char *name){(void)task;(void)name;Error_Handler();}
static void start_ao(void){QF_init();QF_poolInit(pool,sizeof pool,sizeof(Msg));
QActive_ctor(&sensor.super,Q_STATE_CAST(sensor_init));QActive_ctor(&controller.super,Q_STATE_CAST(ctl_init));QActive_ctor(&console.super,Q_STATE_CAST(console_init));QActive_ctor(&tx.super,Q_STATE_CAST(tx_init));
QTimeEvt_ctorX(&sensor.timer,&sensor.super,SAMPLE,0);QTimeEvt_ctorX(&console.timer,&console.super,POLL,0);QTimeEvt_ctorX(&tx.timer,&tx.super,TX_TICK,0);
QActive_start(&controller.super,4,qc,16,sc,sizeof sc,0);QActive_start(&sensor.super,3,qs,8,ss,sizeof ss,0);QActive_start(&console.super,2,qk,8,sk,sizeof sk,0);QActive_start(&tx.super,1,qt,16,stx,sizeof stx,0);QF_run();}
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
  printf("LAB5: QP/C 8.1.6 | 1/2/3 scenario, p stats, +/- load\r\n");

/* USER CODE END BSP */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */

  start_ao();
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
    if(ready){uint32_t stamp=now_us();if(isr_seen && stamp-last_isr_us<20000){bounce_filtered++;return;}isr_seen=1;last_isr_us=stamp;BaseType_t wake=pdFALSE;Msg *e;Q_NEW_X_FROM_ISR(e,Msg,0,BUTTON);if(e){e->value=stamp;if(!QACTIVE_POST_X_FROM_ISR(&controller.super,&e->super,0,&wake,0))dropped++;}else dropped++;portYIELD_FROM_ISR(wake);}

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


