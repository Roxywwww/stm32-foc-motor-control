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

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "my_foc_bridge.h"  
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
typedef enum
{
  MOTOR_STATE_STOPPED = 0,
  MOTOR_STATE_STARTING,
  MOTOR_STATE_RUNNING,
  MOTOR_STATE_ERROR
} MotorState;

typedef enum
{
  MOTOR_MODE_SPEED = 0,
  MOTOR_MODE_ANGLE
} MotorMode;

typedef enum
{
  MOTOR_ERROR_NONE = 0,
  MOTOR_ERROR_ENCODER = 1,
  MOTOR_ERROR_PWM_START = 2,
  MOTOR_ERROR_UART_OVERFLOW = 3,
  MOTOR_ERROR_BAD_COMMAND = 4,
  MOTOR_ERROR_BAD_TARGET = 5,
  MOTOR_ERROR_BAD_MODE = 6,
  MOTOR_ERROR_COMM_TIMEOUT = 7
} MotorError;

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
#define UART_RX_RING_SIZE       128U
#define UART_COMMAND_SIZE        64U
#define TARGET_SPEED_LIMIT      100.0f
#define ANGLE_FULL_TURN           6.283185307f
#define COMM_WATCHDOG_TIMEOUT_MS 500U
#define LED0_GPIO_PORT            GPIOF
#define LED0_GPIO_PIN             GPIO_PIN_9

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;

TIM_HandleTypeDef htim8;

UART_HandleTypeDef huart1;

/* USER CODE BEGIN PV */
static volatile uint8_t uart_rx_byte = 0U;
static volatile uint8_t uart_rx_ring[UART_RX_RING_SIZE];
static volatile uint16_t uart_rx_head = 0U;
static volatile uint16_t uart_rx_tail = 0U;
static volatile uint8_t uart_rx_overflow = 0U;
static char uart_command[UART_COMMAND_SIZE];
static uint16_t uart_command_length = 0U;

static MotorState motor_state = MOTOR_STATE_STOPPED;
static MotorMode motor_mode = MOTOR_MODE_SPEED;
static MotorError motor_error = MOTOR_ERROR_NONE;
static float target_value = 0.0f;
static uint32_t next_control_tick = 0U;
static uint32_t last_control_activity_tick = 0U;
static uint32_t last_heartbeat_sequence = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_TIM8_Init(void);
static void MX_USART1_UART_Init(void);
/* USER CODE BEGIN PFP */
static void Serial_StartReceive(void);
static void Serial_Service(void);
static void Process_Command(char *command);
static const char *Motor_StateName(MotorState state);
static const char *Motor_ModeName(MotorMode mode);
static float Normalize_AngleTarget(float angle);
static void Motor_StopCommand(void);
static void Motor_CommunicationTimeout(void);
static void Control_WatchdogRefresh(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
int fputc(int ch, FILE *f)
{
    HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1, 100);
    return ch;
}

static const char *Motor_StateName(MotorState state)
{
  switch (state)
  {
    case MOTOR_STATE_STARTING:
      return "STARTING";
    case MOTOR_STATE_RUNNING:
      return "RUNNING";
    case MOTOR_STATE_ERROR:
      return "ERROR";
    case MOTOR_STATE_STOPPED:
    default:
      return "STOPPED";
  }
}

static const char *Motor_ModeName(MotorMode mode)
{
  return (mode == MOTOR_MODE_ANGLE) ? "ANGLE" : "SPEED";
}

static float Normalize_AngleTarget(float angle)
{
  angle = fmodf(angle, ANGLE_FULL_TURN);
  if (angle < 0.0f)
  {
    angle += ANGLE_FULL_TURN;
  }
  return angle;
}

static void Control_WatchdogRefresh(void)
{
  last_control_activity_tick = HAL_GetTick();
}

static void Motor_StopCommand(void)
{
  foc_stop();
  target_value = 0.0f;
  motor_error = MOTOR_ERROR_NONE;
  motor_state = MOTOR_STATE_STOPPED;
}

static void Motor_CommunicationTimeout(void)
{
  foc_stop();
  target_value = 0.0f;
  motor_error = MOTOR_ERROR_COMM_TIMEOUT;
  motor_state = MOTOR_STATE_STOPPED;
}

static void Serial_StartReceive(void)
{
  HAL_NVIC_SetPriority(USART1_IRQn, 5U, 0U);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
  if (HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart_rx_byte, 1U) != HAL_OK)
  {
    motor_error = MOTOR_ERROR_UART_OVERFLOW;
  }
}

static void Process_Command(char *command)
{
  char *argument;
  char *end;
  size_t length;
  float value;
  unsigned long sequence_value;
  int number_present;

  while (*command == ' ' || *command == '\t')
  {
    command++;
  }

  length = strlen(command);
  while (length > 0U && (command[length - 1U] == ' ' || command[length - 1U] == '\t'))
  {
    command[--length] = '\0';
  }

  if (strcmp(command, "PING") == 0)
  {
    printf("PONG\r\n");
    return;
  }

  if (strcmp(command, "LED ON") == 0)
  {
    HAL_GPIO_WritePin(LED0_GPIO_PORT, LED0_GPIO_PIN, GPIO_PIN_RESET);
    printf("OK LED ON\r\n");
    return;
  }

  if (strcmp(command, "LED OFF") == 0)
  {
    HAL_GPIO_WritePin(LED0_GPIO_PORT, LED0_GPIO_PIN, GPIO_PIN_SET);
    printf("OK LED OFF\r\n");
    return;
  }

  if (strncmp(command, "HEARTBEAT", 9U) == 0 &&
      (command[9] == ' ' || command[9] == '\t'))
  {
    argument = &command[10];
    while (*argument == ' ' || *argument == '\t')
    {
      argument++;
    }

    errno = 0;
    sequence_value = strtoul(argument, &end, 10);
    number_present = (argument != end && *argument >= '0' && *argument <= '9');
    while (*end == ' ' || *end == '\t')
    {
      end++;
    }

    if (!number_present || *end != '\0' || errno == ERANGE)
    {
      motor_error = MOTOR_ERROR_BAD_COMMAND;
      printf("ERR BAD_HEARTBEAT CODE=%u\r\n", (unsigned int)motor_error);
      return;
    }

    last_heartbeat_sequence = (uint32_t)sequence_value;
    Control_WatchdogRefresh();
    printf("ACK HEARTBEAT %lu\r\n",
           (unsigned long)last_heartbeat_sequence);
    return;
  }

  if (strncmp(command, "MODE", 4U) == 0 &&
      (command[4] == ' ' || command[4] == '\t'))
  {
    if (motor_state != MOTOR_STATE_STOPPED)
    {
      printf("ERR BUSY STATE=%s\r\n", Motor_StateName(motor_state));
      return;
    }

    argument = &command[5];
    while (*argument == ' ' || *argument == '\t')
    {
      argument++;
    }

    if (strcmp(argument, "SPEED") == 0)
    {
      motor_mode = MOTOR_MODE_SPEED;
    }
    else if (strcmp(argument, "ANGLE") == 0)
    {
      motor_mode = MOTOR_MODE_ANGLE;
    }
    else
    {
      motor_error = MOTOR_ERROR_BAD_MODE;
      printf("ERR BAD_MODE OPTIONS=SPEED|ANGLE CODE=%u\r\n",
             (unsigned int)motor_error);
      return;
    }

    target_value = 0.0f;
    motor_error = MOTOR_ERROR_NONE;
    Control_WatchdogRefresh();
    printf("OK MODE=%s TARGET=0.000\r\n", Motor_ModeName(motor_mode));
    return;
  }

  if (strcmp(command, "START") == 0)
  {
    if (motor_state == MOTOR_STATE_STARTING || motor_state == MOTOR_STATE_RUNNING)
    {
      printf("ERR BUSY STATE=%s\r\n", Motor_StateName(motor_state));
      return;
    }

    motor_error = MOTOR_ERROR_NONE;
    if (!foc_prepare())
    {
      foc_stop();
      target_value = 0.0f;
      motor_error = MOTOR_ERROR_ENCODER;
      motor_state = MOTOR_STATE_ERROR;
      printf("ERR ENCODER CODE=%u\r\n", (unsigned int)motor_error);
      return;
    }

    if (!foc_start_alignment())
    {
      foc_stop();
      target_value = 0.0f;
      motor_error = MOTOR_ERROR_PWM_START;
      motor_state = MOTOR_STATE_ERROR;
      printf("ERR PWM_START CODE=%u\r\n", (unsigned int)motor_error);
      return;
    }

    motor_state = MOTOR_STATE_STARTING;
    Control_WatchdogRefresh();
    printf("OK STARTING MODE=%s\r\n", Motor_ModeName(motor_mode));
    return;
  }

  if (strcmp(command, "STOP") == 0)
  {
    Motor_StopCommand();
    Control_WatchdogRefresh();
    printf("OK STOPPED\r\n");
    return;
  }

  if (strcmp(command, "STATUS") == 0)
  {
    printf("STATUS STATE=%s MODE=%s TARGET=%.3f SPEED_TARGET=%.2f SPEED=%.2f ANGLE=%.3f POSITION=%.3f POSITION_ERROR=%.3f TORQUE=%.3f PWM=%.1f ERROR=%u\r\n",
           Motor_StateName(motor_state), Motor_ModeName(motor_mode), target_value,
           foc_get_velocity_target(), foc_get_velocity(), foc_get_angle(),
           foc_get_position(), foc_get_position_error(), foc_get_torque(), foc_get_pwm_percent(),
           (unsigned int)motor_error);
    return;
  }

  if (strncmp(command, "TARGET", 6U) == 0 &&
      (command[6] == ' ' || command[6] == '\t'))
  {
    argument = &command[7];
    while (*argument == ' ' || *argument == '\t')
    {
      argument++;
    }

    value = strtof(argument, &end);
    number_present = (argument != end);
    while (*end == ' ' || *end == '\t')
    {
      end++;
    }

    if (!number_present || *end != '\0' || !isfinite(value))
    {
      motor_error = MOTOR_ERROR_BAD_TARGET;
      printf("ERR BAD_TARGET MODE=%s EXPECT=FINITE CODE=%u\r\n",
             Motor_ModeName(motor_mode), (unsigned int)motor_error);
      return;
    }

    if (motor_mode == MOTOR_MODE_SPEED &&
        (value > TARGET_SPEED_LIMIT || value < -TARGET_SPEED_LIMIT))
    {
      motor_error = MOTOR_ERROR_BAD_TARGET;
      printf("ERR BAD_TARGET MODE=SPEED RANGE=-%.1f..%.1f CODE=%u\r\n",
             TARGET_SPEED_LIMIT, TARGET_SPEED_LIMIT,
             (unsigned int)motor_error);
      return;
    }

    target_value = (motor_mode == MOTOR_MODE_ANGLE) ?
                   Normalize_AngleTarget(value) : value;
    motor_error = MOTOR_ERROR_NONE;
    Control_WatchdogRefresh();
    printf("OK TARGET=%.3f MODE=%s\r\n",
           target_value, Motor_ModeName(motor_mode));
    return;
  }

  motor_error = MOTOR_ERROR_BAD_COMMAND;
  printf("ERR BAD_COMMAND CODE=%u\r\n", (unsigned int)motor_error);
}

static void Serial_Service(void)
{
  uint8_t value;

  if (uart_rx_overflow != 0U)
  {
    uart_rx_overflow = 0U;
    uart_command_length = 0U;
    motor_error = MOTOR_ERROR_UART_OVERFLOW;
    printf("ERR UART_OVERFLOW CODE=%u\r\n", (unsigned int)motor_error);
  }

  while (uart_rx_tail != uart_rx_head)
  {
    value = uart_rx_ring[uart_rx_tail];
    uart_rx_tail = (uint16_t)((uart_rx_tail + 1U) % UART_RX_RING_SIZE);

    if (value == '\r')
    {
      continue;
    }

    if (value == '\n')
    {
      if (uart_command_length > 0U)
      {
        uart_command[uart_command_length] = '\0';
        Process_Command(uart_command);
        uart_command_length = 0U;
      }
      continue;
    }

    if (value == 0x08U || value == 0x7FU)
    {
      if (uart_command_length > 0U)
      {
        uart_command_length--;
      }
      continue;
    }

    if (value >= 0x20U && value <= 0x7EU)
    {
      if (uart_command_length < (UART_COMMAND_SIZE - 1U))
      {
        uart_command[uart_command_length++] = (char)value;
      }
      else
      {
        uart_command_length = 0U;
        motor_error = MOTOR_ERROR_BAD_COMMAND;
        printf("ERR COMMAND_TOO_LONG CODE=%u\r\n", (unsigned int)motor_error);
      }
    }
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
  MX_I2C1_Init();
  MX_TIM8_Init();
  MX_USART1_UART_Init();
  /* USER CODE BEGIN 2 */
  Motor_StopCommand();
  if (!foc_prepare())
  {
    motor_error = MOTOR_ERROR_ENCODER;
  }
  foc_stop();
  Serial_StartReceive();
  printf("READY STATE=STOPPED MODE=SPEED TARGET=0.000 PWM=0 ERROR=%u\r\n",
         (unsigned int)motor_error);
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    uint32_t now;
    int alignment_result;

    Serial_Service();
    now = HAL_GetTick();

    if (motor_state == MOTOR_STATE_STARTING)
    {
      alignment_result = foc_poll_alignment();
      if (alignment_result > 0)
      {
        motor_state = MOTOR_STATE_RUNNING;
        motor_error = MOTOR_ERROR_NONE;
        next_control_tick = now;
        last_control_activity_tick = now;
        printf("OK STARTED MODE=%s TARGET=%.3f\r\n",
               Motor_ModeName(motor_mode), target_value);
      }
      else if (alignment_result < 0)
      {
        foc_stop();
        target_value = 0.0f;
        motor_error = MOTOR_ERROR_ENCODER;
        motor_state = MOTOR_STATE_ERROR;
        printf("ERR ENCODER CODE=%u\r\n", (unsigned int)motor_error);
      }
    }

    if (motor_state == MOTOR_STATE_RUNNING &&
        (uint32_t)(now - last_control_activity_tick) > COMM_WATCHDOG_TIMEOUT_MS)
    {
      Motor_CommunicationTimeout();
      printf("ERR COMM_TIMEOUT CODE=%u\r\n", (unsigned int)motor_error);
    }

    if (motor_state == MOTOR_STATE_RUNNING &&
        (int32_t)(now - next_control_tick) >= 0)
    {
      next_control_tick += LOOP_PERIOD_MS;
      if ((int32_t)(now - next_control_tick) > (int32_t)(10U * LOOP_PERIOD_MS))
      {
        next_control_tick = now + LOOP_PERIOD_MS;
      }

      if (motor_mode == MOTOR_MODE_ANGLE)
      {
        (void)positionLoop(target_value);
      }
      else
      {
        (void)velocityLoop(target_value);
      }
      if (!foc_sensor_ok())
      {
        foc_stop();
        target_value = 0.0f;
        motor_error = MOTOR_ERROR_ENCODER;
        motor_state = MOTOR_STATE_ERROR;
        printf("ERR ENCODER CODE=%u\r\n", (unsigned int)motor_error);
      }
    }
  /* USER CODE END 3 */
}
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 8;
  RCC_OscInitStruct.PLL.PLLN = 336;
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
  hi2c1.Init.ClockSpeed = 100000;
  hi2c1.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c1.Init.OwnAddress1 = 0;
  hi2c1.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c1.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c1.Init.OwnAddress2 = 0;
  hi2c1.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c1.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C1_Init 2 */

  /* USER CODE END I2C1_Init 2 */

}

/**
  * @brief TIM8 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM8_Init(void)
{

  /* USER CODE BEGIN TIM8_Init 0 */

  /* USER CODE END TIM8_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM8_Init 1 */

  /* USER CODE END TIM8_Init 1 */
  htim8.Instance = TIM8;
  htim8.Init.Prescaler = 0;
  htim8.Init.CounterMode = TIM_COUNTERMODE_CENTERALIGNED1;
  htim8.Init.Period = 4199;
  htim8.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim8.Init.RepetitionCounter = 0;
  htim8.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim8, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim8) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim8, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim8, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 120;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_ENABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim8, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM8_Init 2 */

  /* USER CODE END TIM8_Init 2 */
  HAL_TIM_MspPostInit(&htim8);

}

/**
  * @brief USART1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 1000000;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */

  /* USER CODE END USART1_Init 2 */

}

/**
  * @brief GPIO Initialization Function
  * @param None
  * @retval None
  */
static void MX_GPIO_Init(void)
{
/* USER CODE BEGIN MX_GPIO_Init_1 */
  GPIO_InitTypeDef GPIO_InitStruct = {0};
/* USER CODE END MX_GPIO_Init_1 */

  /* GPIO Ports Clock Enable */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

/* USER CODE BEGIN MX_GPIO_Init_2 */
  __HAL_RCC_GPIOF_CLK_ENABLE();
  HAL_GPIO_WritePin(LED0_GPIO_PORT, LED0_GPIO_PIN, GPIO_PIN_SET);

  GPIO_InitStruct.Pin = LED0_GPIO_PIN;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED0_GPIO_PORT, &GPIO_InitStruct);
/* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  uint16_t next_head;

  if (huart->Instance == USART1)
  {
    next_head = (uint16_t)((uart_rx_head + 1U) % UART_RX_RING_SIZE);
    if (next_head != uart_rx_tail)
    {
      uart_rx_ring[uart_rx_head] = uart_rx_byte;
      uart_rx_head = next_head;
    }
    else
    {
      uart_rx_overflow = 1U;
    }

    (void)HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart_rx_byte, 1U);
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART1)
  {
    uart_rx_overflow = 1U;
    (void)HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart_rx_byte, 1U);
  }
}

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

#ifdef  USE_FULL_ASSERT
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
