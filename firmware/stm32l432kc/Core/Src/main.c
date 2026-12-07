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
#include "cmsis_os.h"
#include "i2c.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

#include "Mission_Data.h"
#include "Sensors_Manager.h"
#include "Mission_Manager.h"
#include "Bridge_Manager.h"
#include "GPS_Manager.h"
#include "ekf_orientation.h"
#include "FreeRTOS.h"
#include "task.h"
#include "Motor_Manager.h"
#include "M5_politicas_entrenadas.h"

/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define MOTOR_BENCH_TEST 0
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
volatile int32_t dbg_lora_tx = -1;
volatile uint32_t dbg_lora_bytes = 0;
volatile char dbg_lora_respuesta[32] = {0};
volatile uint32_t dbg_ipsr_inicio = 999;
volatile uint32_t dbg_ipsr_antes_rtos = 999;
volatile uint32_t dbg_icsr_antes_rtos = 999;
volatile uint32_t dbg_primask_antes_rtos = 999;
volatile uint32_t dbg_basepri_antes_rtos = 999;

volatile int32_t dbg_kernel_init = -999;
volatile int32_t dbg_kernel_state = -999;
volatile uint8_t dbg_accion_agente = 255;
volatile uint32_t dbg_ipsr = 999;
volatile uint32_t dbg_primask = 999;
volatile uint32_t dbg_basepri = 999;
volatile uint32_t dbg_heap_antes = 0;
volatile uint32_t dbg_tareas_antes = 0;

volatile int32_t dbg_resultado_kernel = -999;

volatile uint32_t dbg_heap_despues = 0;
volatile uint32_t dbg_tareas_despues = 0;
Mission_Data_t cansatData = { 0 }; // Esta es la variable global que todos leen
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
void MX_FREERTOS_Init(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */
	dbg_ipsr_inicio = __get_IPSR();
  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */

  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  MX_GPIO_Init();
  MX_TIM1_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_I2C3_Init();
  MX_TIM2_Init();
  MX_TIM15_Init();
  MX_TIM16_Init();
  /* USER CODE BEGIN 2 */


  /* Servo 1: autogiro */
  HAL_TIM_PWM_Start(&htim1, TIM_CHANNEL_4);

  /* Servo 2: trasladado de TIM15 a TIM16 */
  HAL_TIM_PWM_Start(&htim16, TIM_CHANNEL_1);

  /* Actuador de despliegue */
  HAL_TIM_PWM_Start(&htim2, TIM_CHANNEL_2);

  HAL_GPIO_WritePin(GPIOB, GPIO_PIN_7, GPIO_PIN_RESET);


  /* Inicializar motores detenidos */





  Motor_Manager_Init();

  #if MOTOR_BENCH_TEST

      /* Mantener accion AVANZAR activa */
      Motor_Manager_Execute(ATISQUE_RETROCEDER);

  #endif




	/* PRUEBA DE AISLAMIENTO: desactivar recepcion GPS */

	GPS_Init();

	/* PRUEBA INICIAL DEL RYLR998 */
	HAL_Delay(600);

	uint8_t comando_lora[] = "AT\r\n";

	dbg_lora_tx = (int32_t)HAL_UART_Transmit(
	    &huart2,
	    comando_lora,
	    sizeof(comando_lora) - 1U,
	    500
	);

	if (dbg_lora_tx == HAL_OK)
	{
	    for (uint32_t i = 0;
	         i < sizeof(dbg_lora_respuesta) - 1U;
	         i++)
	    {
	        uint8_t recibido = 0;

	        HAL_StatusTypeDef estado = HAL_UART_Receive(
	            &huart2,
	            &recibido,
	            1,
	            200
	        );

	        if (estado != HAL_OK)
	        {
	            break;
	        }

	        dbg_lora_respuesta[i] = (char)recibido;
	        dbg_lora_bytes = i + 1U;

	        if (recibido == '\n')
	        {
	            break;
	        }
	    }
	}

	/* Prueba de inferencia del agente entrenado */
	dbg_accion_agente = ATISQUE_POLITICA_SEMIGRADIENTE[2];

	/* Diagnostico del contexto antes de FreeRTOS */
	dbg_ipsr_antes_rtos = __get_IPSR();

	dbg_icsr_antes_rtos =
	    SCB->ICSR & 0x1FFU;

	dbg_primask_antes_rtos = __get_PRIMASK();

	dbg_basepri_antes_rtos = __get_BASEPRI();

  /* USER CODE END 2 */

  /* Init scheduler */
  osKernelInitialize();  /* Call init function for freertos objects (in cmsis_os2.c) */
  MX_FREERTOS_Init();

  /* Start scheduler */
  osKernelStart();

  /* We should never get here as control is now taken by the scheduler */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */

	}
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

  /** Configure the main internal regulator output voltage
  */
  if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1) != HAL_OK)
  {
    Error_Handler();
  }

  /** Configure LSE Drive Capability
  */
  HAL_PWR_EnableBkUpAccess();
  __HAL_RCC_LSEDRIVE_CONFIG(RCC_LSEDRIVE_LOW);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_MSI;

  RCC_OscInitStruct.LSEState = RCC_LSE_OFF;
  RCC_OscInitStruct.MSIState = RCC_MSI_ON;
  RCC_OscInitStruct.MSICalibrationValue = 0;
  RCC_OscInitStruct.MSIClockRange = RCC_MSIRANGE_6;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_MSI;
  RCC_OscInitStruct.PLL.PLLM = 1;
  RCC_OscInitStruct.PLL.PLLN = 36;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV7;
  RCC_OscInitStruct.PLL.PLLQ = RCC_PLLQ_DIV2;
  RCC_OscInitStruct.PLL.PLLR = RCC_PLLR_DIV2;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV1;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }

  /** Enable MSI Auto calibration
  */
  // HAL_RCCEx_EnableMSIPLLMode();HAL_RCCEx_EnableMSIPLLMode();
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  Period elapsed callback in non blocking mode
  * @note   This function is called  when TIM7 interrupt took place, inside
  * HAL_TIM_IRQHandler(). It makes a direct call to HAL_IncTick() to increment
  * a global variable "uwTick" used as application time base.
  * @param  htim : TIM handle
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  /* USER CODE BEGIN Callback 0 */

  /* USER CODE END Callback 0 */
  if (htim->Instance == TIM7)
  {
    HAL_IncTick();
  }
  /* USER CODE BEGIN Callback 1 */

  /* USER CODE END Callback 1 */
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
	while (1) {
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
