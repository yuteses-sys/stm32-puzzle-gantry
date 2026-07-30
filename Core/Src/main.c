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
#include "dma.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "gantry_axis.h"
#include "bsp_oled.h"
#include "bsp_servo.h"
#include "k230_uart.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define AXIS_TEST_PULSE_HZ 3000U
#define AXIS_TEST_PULSE_COUNT 1000U
#define SERVO_TEST_ENABLE 1U
#define SERVO_TEST_INTERVAL_MS 2000U
#define SERVO_TEST_MIN_ANGLE_DEG 45U
#define SERVO_TEST_MAX_ANGLE_DEG 135U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
static uint32_t home_display_tick = 0U;
#if SERVO_TEST_ENABLE
static uint32_t servo_test_tick = 0U;
static uint16_t servo_test_angle_deg = SERVO_TEST_MIN_ANGLE_DEG;
#endif
static volatile uint32_t k230_received_frame_count = 0U;
static volatile uint8_t k230_last_message_type = 0U;
static volatile uint16_t k230_last_plan_id = 0U;
static K230_UART_Job_t k230_last_job;
static K230_UART_K230Heartbeat_t k230_last_heartbeat;
static volatile uint8_t k230_job_received = 0U;
static volatile uint8_t k230_heartbeat_received = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void App_UpdateHomeDisplay(void);
static void App_HandleK230Frame(const K230_UART_Frame_t *frame);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void App_UpdateHomeDisplay(void)
{
  bool x_home_triggered =
      GantryAxis_IsHomeSwitchTriggered(GANTRY_AXIS_X);
  bool y_home_triggered =
      GantryAxis_IsHomeSwitchTriggered(GANTRY_AXIS_Y);

  BSP_OLED_ShowString(0U, 0U, "X HOME:", 1U);
  BSP_OLED_ShowString(54U, 0U,
                      x_home_triggered ? "ON " : "OFF", 1U);
  BSP_OLED_ShowString(0U, 16U, "Y HOME:", 1U);
  BSP_OLED_ShowString(54U, 16U,
                      y_home_triggered ? "ON " : "OFF", 1U);
  BSP_OLED_ShowString(0U, 32U,
                      (x_home_triggered && y_home_triggered) ?
                          "XY HOME:OK" : "XY HOME:NO",
                      1U);
  BSP_OLED_Refresh();
}

static void App_HandleK230Frame(const K230_UART_Frame_t *frame)
{
  if (frame == NULL)
  {
    return;
  }

  ++k230_received_frame_count;
  k230_last_message_type = frame->type;
  k230_last_plan_id = frame->plan_id;

  if (K230_UART_DecodeJob(frame, &k230_last_job))
  {
    k230_job_received = 1U;
  }

  if (K230_UART_DecodeK230Heartbeat(frame,
                                    &k230_last_heartbeat))
  {
    k230_heartbeat_received = 1U;
  }
}

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */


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
  MX_DMA_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_USART1_UART_Init();
  MX_UART5_Init();
  MX_TIM12_Init();
  /* USER CODE BEGIN 2 */

  if (K230_UART_Init(App_HandleK230Frame) != K230_UART_OK)
  {
    Error_Handler();
  }

  if (K230_UART_SendHello() != K230_UART_OK)
  {
    Error_Handler();
  }

  GantryAxis_Init();
  BSP_OLED_Init();
  if (BSP_Servo_Init() != BSP_SERVO_OK)
  {
    Error_Handler();
  }
  App_UpdateHomeDisplay();
  (void)GantryAxis_SetXSpeed(AXIS_TEST_PULSE_HZ);
  (void)GantryAxis_SetYSpeed(AXIS_TEST_PULSE_HZ);
  (void)GantryAxis_SetZSpeed(AXIS_TEST_PULSE_HZ); 
  GantryAxis_MoveZUp(100U);
  GantryAxis_SetZSafeReference();

  // GantryAxis_Home(GANTRY_AXIS_X, 20000U);
  // GantryAxis_Home(GANTRY_AXIS_Y, 20000U);

  // (void)GantryAxis_MoveYTowardMotor(AXIS_TEST_PULSE_COUNT);
  // HAL_Delay(200U);
  // (void)GantryAxis_MoveYAwayFromMotor(AXIS_TEST_PULSE_COUNT);
  // HAL_Delay(200U);

  // (void)GantryAxis_MoveXTowardMotor(AXIS_TEST_PULSE_COUNT);
  // HAL_Delay(200U);
  // (void)GantryAxis_MoveXAwayFromMotor(AXIS_TEST_PULSE_COUNT);
  // HAL_Delay(200U);

  // (void)GantryAxis_MoveZUp(3000);
  // HAL_Delay(200U);
  (void)GantryAxis_MoveZDown(2000);

  GantryAxis_StopAll();
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    K230_UART_Process();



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
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSI;
  RCC_OscInitStruct.HSIState = RCC_HSI_ON;
  RCC_OscInitStruct.HSICalibrationValue = RCC_HSICALIBRATION_DEFAULT;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSI;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 168;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */


/* USER CODE END 4 */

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
