/* USER CODE BEGIN Header */
/**
  ****************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ****************************************************************************
  * @attention
  *
  * Copyright (c) 2026 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ****************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "motor.h"
#include "encoder.h"
#include "mpu.h"
#include "pid.h"
#include "bluetooth.h"
#include "motion.h"
#include <stdio.h>
#include <string.h>
#include <math.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* USER CODE BEGIN PD */
#define CONTROL_HZ              200U
#define ANGLE_SETPOINT_DEG      1.4f

/* Set these gains after tuning. Zero gains intentionally prevent arming. */
#define ANGLE_KP               12.5f
#define ANGLE_KI               0.06f
#define ANGLE_KD               0.163f

#define PID_INTEGRAL_LIMIT      20.0f
#define PID_OUTPUT_LIMIT        95.0f
#define FALL_ANGLE_DEG          25.0f
#define ARM_ANGLE_DEG           45.0f
/* Change to -1 only if the physical correction direction is reversed. */
#define CONTROL_SIGN            1.0f

#define MPU_CALIB_SAMPLES       800U
#define STATUS_PERIOD_MS        800U
#define STATUS_WHILE_ARMED      0

/* ---- Speed loop (outer loop): doc encoder, chinh goc nghieng de xe khong troi ----
   Cascade: toc do trung binh -> PI -> bu vao goc dat (ANGLE_SETPOINT_DEG). */
#define SPEED_SETPOINT_MPS      0.0f
#define SPEED_KP                52.0f
#define SPEED_KI                2.5f
#define SPEED_ANGLE_LIMIT_DEG   25.2f
#define SPEED_LPF_ALPHA         0.10f



#define SPEED_CTRL_SIGN         1.0f

#define UART_RX_BUF_SIZE        64U
#define UART_TX_BUF_SIZE        512U
/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
I2C_HandleTypeDef hi2c1;
I2C_HandleTypeDef hi2c2;

TIM_HandleTypeDef htim1;
TIM_HandleTypeDef htim3;
TIM_HandleTypeDef htim4;

UART_HandleTypeDef huart2;

/* USER CODE BEGIN PV */
static MPU6050_t mpu_data = {0};
static PIDController angle_pid;
static uint8_t robot_armed = 0U;
static uint32_t last_status_tick = 0U;
static float speed_left = 0.0f;
static float speed_right = 0.0f;
static float speed_filt = 0.0f;      /* toc do trung binh 2 banh sau loc */
static float speed_i_deg = 0.0f;     /* thanh phan tich phan cua vong toc do (do) */
static float speed_angle_cmd = 0.0f; /* goc bu do vong toc do tinh ra (do) */
static char uart_msg[128];

/* Non-static de stm32xxxx_it.c truy cap qua extern */
TIM_HandleTypeDef htim2 = {0};
volatile uint32_t ctrl_overrun_count = 0U;

/* Co dong bo giua ISR va vong lap dieu khien chinh */
static volatile uint8_t  ctrl_tick_pending = 0U;
static volatile uint8_t  emergency_stop_flag = 0U;

/* Lock-free SPSC Ring Buffers cho USART2 */
static volatile uint8_t  uart_rx_buf[UART_RX_BUF_SIZE];
static volatile uint16_t uart_rx_head = 0U;
static volatile uint16_t uart_rx_tail = 0U;

static volatile uint8_t  uart_tx_buf[UART_TX_BUF_SIZE];
static volatile uint16_t uart_tx_head = 0U;
static volatile uint16_t uart_tx_tail = 0U;

static uint8_t uart_irq_mode = 0U;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
static void MX_GPIO_Init(void);
static void MX_I2C1_Init(void);
static void MX_I2C2_Init(void);
static void MX_TIM1_Init(void);
static void MX_TIM3_Init(void);
static void MX_TIM4_Init(void);
static void MX_USART2_UART_Init(void);
/* USER CODE BEGIN PFP */
static void MX_TIM2_Control_Init(void);
static uint8_t UART_RX_Pop(uint8_t *out_ch);
void App_USART2_IRQHandler(void);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
static void DWT_Init(void)
{
    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
    DWT->CYCCNT = 0U;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

static void BT_Print(const char *str)
{
    if (str == NULL) return;

    if (uart_irq_mode == 0U)
    {

        (void)HAL_UART_Transmit(&huart2,
                                (uint8_t *)str,
                                (uint16_t)strlen(str),
                                200U);
        return;
    }


    uint8_t has_data = 0U;
    while (*str != '\0')
    {
        uint16_t next_head = (uint16_t)((uart_tx_head + 1U) % UART_TX_BUF_SIZE);
        if (next_head == uart_tx_tail)
        {

            break;
        }
        uart_tx_buf[uart_tx_head] = (uint8_t)(*str++);
        __DMB();
        uart_tx_head = next_head;
        has_data = 1U;
    }

    if (has_data != 0U)
    {

        NVIC_DisableIRQ(USART2_IRQn);
        __DSB();
        __ISB();
        __HAL_UART_ENABLE_IT(&huart2, UART_IT_TXE);
        NVIC_EnableIRQ(USART2_IRQn);
    }
}

static uint8_t UART_RX_Pop(uint8_t *out_ch)
{
    uint16_t tail = uart_rx_tail;
    if (tail == uart_rx_head)
    {
        return 0U;
    }
    *out_ch = uart_rx_buf[tail];
    __DMB();
    uart_rx_tail = (uint16_t)((tail + 1U) % UART_RX_BUF_SIZE);
    return 1U;
}

static void MX_TIM2_Control_Init(void)
{

    __HAL_RCC_TIM2_CLK_ENABLE();

    uint32_t pclk1 = HAL_RCC_GetPCLK1Freq();
    uint32_t ppre1 = (RCC->CFGR & RCC_CFGR_PPRE1);
    uint32_t tim2_clk = (ppre1 == RCC_CFGR_PPRE1_DIV1) ? pclk1 : (2U * pclk1);

    htim2.Instance = TIM2;
    htim2.Init.Prescaler = (tim2_clk / 1000000U) - 1U;
    htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim2.Init.Period = (1000000U / CONTROL_HZ) - 1U;
    htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;

    if (HAL_TIM_Base_Init(&htim2) != HAL_OK)
    {
        Error_Handler();
    }


    __HAL_TIM_CLEAR_FLAG(&htim2, TIM_FLAG_UPDATE);
}

static void SpeedLoop_Reset(void)
{
    speed_filt = 0.0f;
    speed_i_deg = 0.0f;
    speed_angle_cmd = 0.0f;
}

static float SpeedLoop_Update(float v_left, float v_right, float dt)
{
    float v_avg = 0.5f * (v_left + v_right);
    speed_filt += SPEED_LPF_ALPHA * (v_avg - speed_filt);

    float err = SPEED_CTRL_SIGN * (speed_filt - (SPEED_SETPOINT_MPS + Bluetooth_GetSpeedSetpoint()));


    speed_i_deg += SPEED_KI * err * dt;
    if (speed_i_deg >  SPEED_ANGLE_LIMIT_DEG) speed_i_deg =  SPEED_ANGLE_LIMIT_DEG;
    if (speed_i_deg < -SPEED_ANGLE_LIMIT_DEG) speed_i_deg = -SPEED_ANGLE_LIMIT_DEG;

    float cmd = SPEED_KP * err + speed_i_deg;
    if (cmd >  SPEED_ANGLE_LIMIT_DEG) cmd =  SPEED_ANGLE_LIMIT_DEG;
    if (cmd < -SPEED_ANGLE_LIMIT_DEG) cmd = -SPEED_ANGLE_LIMIT_DEG;

    speed_angle_cmd = cmd;
    return cmd;
}

static void Robot_Disarm(const char *reason)
{
    robot_armed = 0U;
    motor_stop();
    PIDController_Reset(&angle_pid);
    SpeedLoop_Reset();

    if (reason != NULL)
    {
        BT_Print(reason);
    }
}

static void Handle_UART_Command(uint8_t ch)
{
    switch (ch)
    {
        case 'y':
        case 'Y':
            if (robot_armed != 0U) break;
            if (emergency_stop_flag != 0U) break;

            if ((ANGLE_KP == 0.0f) && (ANGLE_KD == 0.0f))
            {
                BT_Print("ERROR: Set ANGLE_KP and ANGLE_KD in main.c first\r\n");
                break;
            }

            if (fabsf((float)mpu_data.KalmanAngleY) > ARM_ANGLE_DEG)
            {
                BT_Print("ARM DENIED: robot angle is not near 0 deg\r\n");
                break;
            }

            PIDController_Reset(&angle_pid);
            SpeedLoop_Reset();
            BT_Print("ROBOT ARMED\r\n");
            robot_armed = 1U;
            break;

        case 'x':
        case 'X':
        case '0':
            emergency_stop_flag = 0U;
            Robot_Disarm("ROBOT DISARMED\r\n");
            break;

        case 'h':
        case 'H':
        case '?':
            if (robot_armed == 0U)
            {
                BT_Print("Commands: A=ARM, X/0=STOP, H/?=HELP\r\n");
            }
            break;

        default:
            break;
    }
}

static void Send_Status(void)
{
    snprintf(uart_msg, sizeof(uart_msg),
             "ANG=%d GY=%d GZ=%d VL=%d VR=%d SC=%d YAW=%d\r\n",
             (int)(mpu_data.KalmanAngleY * 100.0),
             (int)(mpu_data.Gy * 100.0),
             (int)(mpu_data.Gz * 100.0),
             (int)(speed_left * 1000.0f),
             (int)(speed_right * 1000.0f),
             (int)(speed_angle_cmd * 100.0f),
             (int)(Motion_GetYawDeg() * 10.0f));
    BT_Print(uart_msg);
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
  MX_I2C2_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  MX_TIM4_Init();
  MX_USART2_UART_Init();
  /* USER CODE BEGIN 2 */
  /* Keep the motor outputs at zero during all startup checks. */
  if (motor_init() == 0U)
  {
      motor_stop();
      BT_Print("ERROR: motor_init failed\r\n");
      Error_Handler();
  }
  motor_stop();

  configMotorEncoder();

  if (HAL_I2C_IsDeviceReady(&hi2c1, 0xD0U, 3U, 100U) != HAL_OK ||
      MPU6050_Init(&hi2c1) != 0U)
  {
      BT_Print("ERROR: MPU6050 not detected on I2C1\r\n");
      motor_stop();
      Error_Handler();
  }

  BT_Print("Keep robot upright and still: MPU calibration...\r\n");
  uint8_t calib_status = MPU6050_Calibrate(&hi2c1,
                                            &mpu_data,
                                            MPU_CALIB_SAMPLES);
  if (calib_status != MPU6050_CALIB_OK)
  {
      snprintf(uart_msg, sizeof(uart_msg),
               "MPU calibration failed, code=%u\r\n",
               (unsigned int)calib_status);
      BT_Print(uart_msg);
  }

  PIDController_Init(&angle_pid,
                     ANGLE_KP,
                     ANGLE_KI,
                     ANGLE_KD,
                     1.0f / (float)CONTROL_HZ,
                     PID_INTEGRAL_LIMIT,
                     PID_OUTPUT_LIMIT);

  DWT_Init();
  Bluetooth_Init();
  Motion_Init();                       /* [THEM] */

  /* Phan cap uu tien NVIC (PriorityGroup 4): SysTick(0) > TIM2(1) > USART2(2) */
  HAL_NVIC_SetPriority(SysTick_IRQn, 0U, 0U);
  HAL_NVIC_SetPriority(TIM2_IRQn, 1U, 0U);
  HAL_NVIC_SetPriority(USART2_IRQn, 2U, 0U);

  /* Khoi tao Timer ngat 200Hz */
  MX_TIM2_Control_Init();

  /* Xa du lieu/co loi rac tren USART2 trong luc calib truoc khi bat ngat */
  while (__HAL_UART_GET_FLAG(&huart2, UART_FLAG_RXNE) != RESET)
  {
      volatile uint32_t flush_dr = huart2.Instance->DR;
      (void)flush_dr;
  }
  __HAL_UART_CLEAR_OREFLAG(&huart2);

  uart_irq_mode = 1U;
  __HAL_UART_ENABLE_IT(&huart2, UART_IT_RXNE);
  HAL_NVIC_EnableIRQ(USART2_IRQn);

  uint32_t last_control_cycle = DWT->CYCCNT;
  last_status_tick = HAL_GetTick();

  HAL_NVIC_EnableIRQ(TIM2_IRQn);
  if (HAL_TIM_Base_Start_IT(&htim2) != HAL_OK)
  {
      Error_Handler();
  }

  BT_Print("MPU calibration OK\r\n");
  BT_Print("A=ARM | X/0=STOP | H/?=HELP\r\n");
  BT_Print("Interrupt-driven 200Hz loop + Non-blocking UART ready.\r\n");
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
      /* 1. Xu ly toan bo ky tu nhan duoc tu USART2 RX ISR */
      uint8_t rx_ch;
      while (UART_RX_Pop(&rx_ch) != 0U)
      {
          if (Bluetooth_FeedByte(rx_ch) == 0U)
          {
              Handle_UART_Command(rx_ch);
          }
      }

      /* Du phong truong hop 'X'/'0' den luc RX buffer dang day */
      if (emergency_stop_flag != 0U)
      {
          emergency_stop_flag = 0U;
          Robot_Disarm("ROBOT DISARMED\r\n");
      }

      /* 2. Doc va xoa co ngat 200 Hz mot cach nguyen tu (atomic) */
      uint8_t pending_ticks = 0U;
      uint32_t primask = __get_PRIMASK();
      __disable_irq();
      if (ctrl_tick_pending != 0U)
      {
          pending_ticks = ctrl_tick_pending;
          ctrl_tick_pending = 0U;
      }
      if (primask == 0U)
      {
          __enable_irq();
      }

      /* 3. Bottom-Half: Thuc thi I2C + Encoder + PID trong Thread Mode (khong deadlock SysTick) */
      if (pending_ticks != 0U)
      {
          uint32_t now_cycle = DWT->CYCCNT;
          uint32_t elapsed_cycles = now_cycle - last_control_cycle;
          last_control_cycle = now_cycle;
          float dt = (float)elapsed_cycles / (float)SystemCoreClock;

          /* Fail-safe neu chu ky bi tre qua nguong hoac bi bo qua nhieu nhip TIM2 */
          if ((dt <= 0.0f) || (dt > 0.06f) || (pending_ticks > 3U))
          {
              if (robot_armed != 0U)
                  Robot_Disarm("SAFETY STOP: control loop timing error\r\n");
              else
                  motor_stop();
          }
          else
          {
              MPU6050_Read_All(&hi2c1, &mpu_data, (double)dt);

              if (HAL_I2C_GetError(&hi2c1) != HAL_I2C_ERROR_NONE)
              {
                  if (robot_armed != 0U)
                      Robot_Disarm("SAFETY STOP: MPU I2C error\r\n");
                  else
                      motor_stop();
              }
              else
              {
                  Encoder_Update(dt, &speed_left, &speed_right);
                  Bluetooth_Update(dt, robot_armed);

                  float angle = (float)mpu_data.KalmanAngleY;
                  float gyro_y = (float)mpu_data.Gy;

                  /* [THEM] Mac dinh khong lam gi (MOTION_FAST_SPEED = 0) */
                  Motion_SpeedUpdate(dt, leftCount, rightCount, gyro_y, &speed_left, &speed_right);

                  if (!isfinite(angle) || !isfinite(gyro_y) ||
                      (fabsf(angle) > FALL_ANGLE_DEG))
                  {
                      if (robot_armed != 0U)
                          Robot_Disarm("SAFETY STOP: robot tilted/fallen\r\n");
                      else
                          motor_stop();
                  }
                  else if ((robot_armed != 0U) && (emergency_stop_flag == 0U))
                  {
                      /* Vong ngoai: toc do -> bu goc dat */
                      float angle_sp = ANGLE_SETPOINT_DEG +
                                       SpeedLoop_Update(speed_left, speed_right, dt);

                      PIDController_Update(&angle_pid,
                                           angle_sp,
                                           gyro_y,
                                           angle,
                                           dt);

                      float output = CONTROL_SIGN * angle_pid.motor_output;

                      /* Kiem tra co dung khan cap lan cuoi ngay truoc khi cap xung */
                      if (emergency_stop_flag != 0U)
                      {
                          motor_stop();
                      }
                      else
                      {
                          float turn = Bluetooth_GetTurnPct();

                          /* [THEM] PID giu huong: cong them vao turn, khong anh huong vong thang bang */
                          float yaw_corr = Motion_YawUpdate(dt, (float)mpu_data.Gz, turn, robot_armed);
                          turn = Motion_LimitTurn(output, turn + yaw_corr);
                          if (Motion_YawFaultTake() != 0U)
                          {
                              BT_Print("YAW FAULT: yaw hold OFF (check MOTION_YAW_SIGN)\r\n");
                          }

                          motor_set(output + turn, output - turn);
                      }
                  }
                  else
                  {
                      motor_stop();
                      (void)Motion_YawUpdate(dt, 0.0f, 0.0f, 0U);   /* [THEM] chua ARM: xoa trang thai giu huong */
                  }
              }
          }
      }

      /* 4. Gui telemetry khong blocking khi o trang thai DISARMED */
      if (((robot_armed == 0U) || (STATUS_WHILE_ARMED != 0)) &&
          ((HAL_GetTick() - last_status_tick) >= STATUS_PERIOD_MS))
      {
          last_status_tick = HAL_GetTick();
          Send_Status();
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
  RCC_OscInitStruct.PLL.PLLM = 25;
  RCC_OscInitStruct.PLL.PLLN = 192;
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
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV1;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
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
  hi2c1.Init.ClockSpeed = 400000;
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
  * @brief I2C2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_I2C2_Init(void)
{

  /* USER CODE BEGIN I2C2_Init 0 */

  /* USER CODE END I2C2_Init 0 */

  /* USER CODE BEGIN I2C2_Init 1 */

  /* USER CODE END I2C2_Init 1 */
  hi2c2.Instance = I2C2;
  hi2c2.Init.ClockSpeed = 400000;
  hi2c2.Init.DutyCycle = I2C_DUTYCYCLE_2;
  hi2c2.Init.OwnAddress1 = 0;
  hi2c2.Init.AddressingMode = I2C_ADDRESSINGMODE_7BIT;
  hi2c2.Init.DualAddressMode = I2C_DUALADDRESS_DISABLE;
  hi2c2.Init.OwnAddress2 = 0;
  hi2c2.Init.GeneralCallMode = I2C_GENERALCALL_DISABLE;
  hi2c2.Init.NoStretchMode = I2C_NOSTRETCH_DISABLE;
  if (HAL_I2C_Init(&hi2c2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN I2C2_Init 2 */

  /* USER CODE END I2C2_Init 2 */

}

/**
  * @brief TIM1 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM1_Init(void)
{

  /* USER CODE BEGIN TIM1_Init 0 */

  /* USER CODE END TIM1_Init 0 */

  TIM_ClockConfigTypeDef sClockSourceConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};
  TIM_OC_InitTypeDef sConfigOC = {0};
  TIM_BreakDeadTimeConfigTypeDef sBreakDeadTimeConfig = {0};

  /* USER CODE BEGIN TIM1_Init 1 */

  /* USER CODE END TIM1_Init 1 */
  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = 4799;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sClockSourceConfig.ClockSource = TIM_CLOCKSOURCE_INTERNAL;
  if (HAL_TIM_ConfigClockSource(&htim1, &sClockSourceConfig) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim1, &sMasterConfig) != HAL_OK)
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
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_4) != HAL_OK)
  {
    Error_Handler();
  }
  sBreakDeadTimeConfig.OffStateRunMode = TIM_OSSR_DISABLE;
  sBreakDeadTimeConfig.OffStateIDLEMode = TIM_OSSI_DISABLE;
  sBreakDeadTimeConfig.LockLevel = TIM_LOCKLEVEL_OFF;
  sBreakDeadTimeConfig.DeadTime = 0;
  sBreakDeadTimeConfig.BreakState = TIM_BREAK_DISABLE;
  sBreakDeadTimeConfig.BreakPolarity = TIM_BREAKPOLARITY_HIGH;
  sBreakDeadTimeConfig.AutomaticOutput = TIM_AUTOMATICOUTPUT_DISABLE;
  if (HAL_TIMEx_ConfigBreakDeadTime(&htim1, &sBreakDeadTimeConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM1_Init 2 */

  /* USER CODE END TIM1_Init 2 */
  HAL_TIM_MspPostInit(&htim1);

}

/**
  * @brief TIM3 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM3_Init(void)
{

  /* USER CODE BEGIN TIM3_Init 0 */

  /* USER CODE END TIM3_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM3_Init 1 */

  /* USER CODE END TIM3_Init 1 */
  htim3.Instance = TIM3;
  htim3.Init.Prescaler = 0;
  htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim3.Init.Period = 65535;
  htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 8;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
  if (HAL_TIM_Encoder_Init(&htim3, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim3, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM3_Init 2 */

  /* USER CODE END TIM3_Init 2 */

}

/**
  * @brief TIM4 Initialization Function
  * @param None
  * @retval None
  */
static void MX_TIM4_Init(void)
{

  /* USER CODE BEGIN TIM4_Init 0 */

  /* USER CODE END TIM4_Init 0 */

  TIM_Encoder_InitTypeDef sConfig = {0};
  TIM_MasterConfigTypeDef sMasterConfig = {0};

  /* USER CODE BEGIN TIM4_Init 1 */

  /* USER CODE END TIM4_Init 1 */
  htim4.Instance = TIM4;
  htim4.Init.Prescaler = 0;
  htim4.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim4.Init.Period = 65535;
  htim4.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim4.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  sConfig.EncoderMode = TIM_ENCODERMODE_TI12;
  sConfig.IC1Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC1Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC1Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC1Filter = 8;
  sConfig.IC2Polarity = TIM_ICPOLARITY_RISING;
  sConfig.IC2Selection = TIM_ICSELECTION_DIRECTTI;
  sConfig.IC2Prescaler = TIM_ICPSC_DIV1;
  sConfig.IC2Filter = 8;
  if (HAL_TIM_Encoder_Init(&htim4, &sConfig) != HAL_OK)
  {
    Error_Handler();
  }
  sMasterConfig.MasterOutputTrigger = TIM_TRGO_RESET;
  sMasterConfig.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
  if (HAL_TIMEx_MasterConfigSynchronization(&htim4, &sMasterConfig) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN TIM4_Init 2 */

  /* USER CODE END TIM4_Init 2 */

}

/**
  * @brief USART2 Initialization Function
  * @param None
  * @retval None
  */
static void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 9600;
  huart2.Init.WordLength = UART_WORDLENGTH_8B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */

  /* USER CODE END USART2_Init 2 */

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
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();

  /* USER CODE BEGIN MX_GPIO_Init_2 */

  /* USER CODE END MX_GPIO_Init_2 */
}

/* USER CODE BEGIN 4 */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance == TIM2)
    {
        if (ctrl_tick_pending < 255U)
        {
            ctrl_tick_pending++;
        }
        if (ctrl_tick_pending > 1U)
        {
            ctrl_overrun_count++;
        }
    }
}

void App_USART2_IRQHandler(void)
{
    uint32_t sr  = huart2.Instance->SR;
    uint32_t cr1 = huart2.Instance->CR1;

    /* 1. Nhan du lieu RXNE (doc SR roi doc DR se xoa RXNE va ca ORE/FE/NE/PE neu co) */
    if (((cr1 & USART_CR1_RXNEIE) != 0U) && ((sr & USART_SR_RXNE) != 0U))
    {
        uint8_t ch = (uint8_t)(huart2.Instance->DR & 0xFFU);

        if ((ch == (uint8_t)'x') || (ch == (uint8_t)'X') || (ch == (uint8_t)'0'))
        {
            emergency_stop_flag = 1U;
        }

        uint16_t next_head = (uint16_t)((uart_rx_head + 1U) % UART_RX_BUF_SIZE);
        if (next_head != uart_rx_tail)
        {
            uart_rx_buf[uart_rx_head] = ch;
            __DMB();
            uart_rx_head = next_head;
        }
    }
    else if (((cr1 & USART_CR1_RXNEIE) != 0U) &&
             ((sr & (USART_SR_ORE | USART_SR_FE | USART_SR_NE | USART_SR_PE)) != 0U))
    {
        /* Truong hop ORE bat khi RXNE=0: doc DR sau khi da doc SR de xoa co loi [RM0383] */
        volatile uint32_t dummy_dr = huart2.Instance->DR;
        (void)dummy_dr;
    }

    /* 2. Truyen du lieu TXE khong blocking tu TX ring buffer */
    if (((cr1 & USART_CR1_TXEIE) != 0U) && ((sr & USART_SR_TXE) != 0U))
    {
        uint16_t tail = uart_tx_tail;
        if (tail != uart_tx_head)
        {
            huart2.Instance->DR = (uint32_t)uart_tx_buf[tail];
            __DMB();
            uart_tx_tail = (uint16_t)((tail + 1U) % UART_TX_BUF_SIZE);
        }
        else
        {
            __HAL_UART_DISABLE_IT(&huart2, UART_IT_TXE);
        }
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
