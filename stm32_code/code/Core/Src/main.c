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
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */
#include "LK_IMU.h"
#include "Emm_V5.h"
#include "servo.h"
#include "Car_drive.h"
#include "CAM.h"
#include "Menu.h"
/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */
/* 按下 PC0 后先执行前往中心动作，到达中心后由 MEMU 执行合爪。 */
#define MAIN_START_CENTER_ENABLE  (1U)
/* 上电后首次前往场地中心的坐标、行驶朝向和最终朝向。 */
#define MAIN_START_CENTER_X_MM    (1500.0f)
#define MAIN_START_CENTER_Y_MM    (1500.0f)
#define MAIN_START_CENTER_R0_DEG  (45.0f)
#define MAIN_START_CENTER_DIR     (0U)
#define MAIN_START_CENTER_R1_DEG  (45.0f)
/* PC0 启动前，摄像头场地模式/颜色命令的重发周期。 */
#define MAIN_PRE_START_SEND_PERIOD_MS (500U)
/* 推台抬起后再开始运动，等舵机实际抬到位。 */
#define MAIN_PUSHER_SETTLE_MS          (500U)
/*
 * 摄像头俯仰舵机角度（搜索 / 低头复检 / 场地）统一放在
 * main.h 的"舵机角度调试区"（MAIN_CAMERA_Y_*）。放在 main.c 里的宏
 * Menu.c 看不到，所以要改俯仰角去 main.h 那份改。
 *
 * 夹爪与抓取任务全部交给 Menu.c 的状态机处理，这里不再写死舵机动作。
 */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */


/**
 27工创赛智能救援----溯源维度工作室源码
 */
 
 
 
/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* ---- 串口1 VOFA+ 调试：上传误差、接收PID参数 ---- */
#define VOFA_RX_BUF_SIZE     32U
static uint8_t  g_vofa_rx_byte;
static uint8_t  g_vofa_rx_buf[VOFA_RX_BUF_SIZE];
static uint8_t  g_vofa_rx_len;
static uint32_t g_vofa_last_upload_tick;
/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */
static void VOFA_Upload(void);
static void VOFA_HandleByte(uint8_t byte);
static uint8_t VOFA_AppendFloat(char *buf, uint8_t pos, float value);
/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */
/* 自动救援流程已迁移到 APP/memu.c。 */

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
  MX_UART4_Init();
  MX_UART5_Init();
  MX_USART1_UART_Init();
  MX_USART2_UART_Init();
  MX_USART3_UART_Init();
  MX_TIM1_Init();
  MX_TIM3_Init();
  /* USER CODE BEGIN 2 */

//	/* 启动串口1中断接收：接收 VOFA+ 下发的 PID 参数 */
//	(void)HAL_UART_Receive_IT(&huart1, &g_vofa_rx_byte, 1U);

	if (CAM_Init() != HAL_OK)
	{
		Error_Handler();
	}

	/* 初始化两个舵机：PA6 摄像头 Y 轴=70°、PE13 夹爪合拢=50°。 */
  if (Servo_Init() != HAL_OK)
  {
    Error_Handler();
  }

  if (CYZ_Init() != HAL_OK)
  {
    Error_Handler();
  }
  if (CYZ_ZeroAngle() != HAL_OK)
  {
    Error_Handler();
  }
  if (Drive_Init() != HAL_OK)
  {
    Error_Handler();
  }

	/* 小车位于 1 号位置，车头朝向 3 号位置，因此初始航向为 90 度。 */
	Drive_SetPose(0.0f, 0.0f, 90.0f);
	Drive_Stop();
	START_FLAG = 0U;

  /*
   * 上电停车等待 PC0 启动：
   *   PA4(Mode_Pin) 低电平 = 红色场地，发送 RED；
   *   PA4 高电平 = 蓝色场地，发送 BLUE；
   *   等待期间让摄像头保持在 CHANGDI 场地模式，持续输出场地数据；
   *   摄像头尚未切到场地模式时，每 500ms 重发 CHANGDI 和当前颜色命令。
   * 按下 PC0（低电平）后才进入后面的场地中心导航和任务流程。
   */
  {
    uint8_t color_is_blue;
    uint8_t last_color_is_blue;
    uint32_t last_send_tick;

    last_color_is_blue = 0xFFU;
    last_send_tick = 0U;
    CAM_SetReceiveMode(CAM_RECEIVE_COLOR_TARGET);
    while (1)
    {
      uint32_t now;
      uint8_t button_pressed;

      now = HAL_GetTick();
      color_is_blue = (uint8_t)(
          HAL_GPIO_ReadPin(Mode_GPIO_Port, Mode_Pin) != GPIO_PIN_RESET);

      if ((uint32_t)(now - last_send_tick) >= MAIN_PRE_START_SEND_PERIOD_MS)
      {
        if ((last_color_is_blue == 0xFFU) ||
            (color_is_blue != last_color_is_blue))
        {
          (void)CAM_SendCommand(color_is_blue ? "BLUE" : "RED");
          last_color_is_blue = color_is_blue;
        }
        if (CAM_FrameSequence == 0U)
        {
          /* 摄像头可能还没启动完，继续重发场地模式和颜色。 */
          (void)CAM_SendCommand("CHANGDI");
          (void)CAM_SendCommand(color_is_blue ? "BLUE" : "RED");
          last_color_is_blue = color_is_blue;
        }
        last_send_tick = now;
      }

      Drive_Update();
      button_pressed = (uint8_t)(
          HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET);
      if (button_pressed != 0U)
      {
        HAL_Delay(20U);
        if (HAL_GPIO_ReadPin(KEY_GPIO_Port, KEY_Pin) == GPIO_PIN_RESET)
        {
          break;
        }
      }
      HAL_Delay(1U);
    }
  }

  /* 上电去场地中心前抬起前面推台，避免铲刀贴地拖行。 */
  if (Servo_SetAngle(MAIN_PUSHER_SERVO_INDEX,
                     MAIN_PUSHER_UP_DEG) != HAL_OK)
  {
    Error_Handler();
  }
  {
    uint32_t pusher_settle_tick;

    pusher_settle_tick = HAL_GetTick();
    /* 等待推台抬起期间继续 Drive_Update，避免电机反馈超时。 */
    while ((uint32_t)(HAL_GetTick() - pusher_settle_tick) <
           MAIN_PUSHER_SETTLE_MS)
    {
      Drive_Update();
      HAL_Delay(1U);
    }
  }

#if MAIN_START_CENTER_ENABLE
  /* 出发前发送 WULIAO，并准备好到达中心后的自动流程。 */
  if (MEMU_Init() != HAL_OK)
  {
    Error_Handler();
  }

  /* 初始化时下发一次中心目标，并在进入主循环前等待运动完成。 */
  if (Drive_GoTo_Angle(MAIN_START_CENTER_X_MM,
                       MAIN_START_CENTER_Y_MM,
                       MAIN_START_CENTER_R0_DEG,
                       MAIN_START_CENTER_DIR,
                       MAIN_START_CENTER_R1_DEG) != HAL_OK)
  {
    Drive_Stop();
    Error_Handler();
  }

  /* 运动函数是非阻塞的，等待到达期间必须持续更新反馈和电机控制。 */
  while (Drive_GetState() != DRIVE_STATE_ARRIVED)
  {
    Drive_Update();
    if (Drive_GetState() == DRIVE_STATE_ERROR)
    {
      Drive_Stop();
      Error_Handler();
    }
    HAL_Delay(1U);
  }

  /* 到达中心后由 MEMU_Run() 执行合爪并进入搜索。 */

#endif /* MAIN_START_CENTER_ENABLE */

  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
  while (1)
  {



    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
    /* 底盘任务：里程计 + IMU + 导航状态机 + 电机速度指令 */
    Drive_Update();
    /* 救援任务：搜索/跟踪/抓取/运送/投放 */
    MEMU_Run();

//    /* 每 20ms 通过串口1上传航向/距离误差给 VOFA+ */
//    if ((uint32_t)(HAL_GetTick() - g_vofa_last_upload_tick) >= 20U)
//    {
//      g_vofa_last_upload_tick = HAL_GetTick();
//      VOFA_Upload();
//    }

    HAL_Delay(1);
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
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 4;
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
/* ==== 串口1 VOFA+ 通信 ====
 * 上传：FireWater 文本协议 "航向误差,距离误差,航向角,左轮RPM,右轮RPM\\n"
 * 接收：VOFA+ 下发 "kp,kd,dkp\\n"，解析后覆盖航向/距离 PID
 */

/* 把一个 float 以 "xx.xx" 追加到缓冲区，返回新位置 */
static uint8_t VOFA_AppendFloat(char *buf, uint8_t pos, float value)
{
  int32_t scaled;
  uint32_t ip;
  uint32_t fp;
  char digits[12];
  uint8_t n = 0U;
  uint8_t i;

  if (value < 0.0f)
  {
    buf[pos++] = '-';
    value = -value;
  }
  if (value > 99999.0f)
  {
    value = 99999.0f;
  }

  scaled = (int32_t)(value * 100.0f + 0.5f);
  ip = (uint32_t)(scaled / 100);
  fp = (uint32_t)(scaled % 100U);

  if (ip == 0U)
  {
    buf[pos++] = '0';
  }
  else
  {
    while (ip > 0U)
    {
      digits[n++] = (char)('0' + (ip % 10U));
      ip /= 10U;
    }
    for (i = n; i > 0U; i--)
    {
      buf[pos++] = digits[i - 1U];
    }
  }

  buf[pos++] = '.';
  buf[pos++] = (char)('0' + (fp / 10U));
  buf[pos++] = (char)('0' + (fp % 10U));
  return pos;
}

/* FireWater 文本格式上传：航向误差,距离误差,航向角,左轮RPM,右轮RPM */
static void VOFA_Upload(void)
{
  char buf[96];
  uint8_t len = 0U;

  len = VOFA_AppendFloat(buf, len, Drive_GetHeadingErrorDeg());
  buf[len++] = ',';
  len = VOFA_AppendFloat(buf, len, Drive_GetDistanceErrorMm());
  buf[len++] = ',';
  len = VOFA_AppendFloat(buf, len, Drive_GetPose().heading_deg);
  buf[len++] = ',';
  len = VOFA_AppendFloat(buf, len, (float)g_drive_last_left_rpm);
  buf[len++] = ',';
  len = VOFA_AppendFloat(buf, len, (float)g_drive_last_right_rpm);
  buf[len++] = '\n';

  (void)HAL_UART_Transmit(&huart1, (uint8_t *)buf, len, 20U);
}

/* 解析 "a,b,c" 形式的浮点数，返回成功个数 */
static uint8_t VOFA_ParseFloats(const char *str, float *out, uint8_t max_count)
{
  uint8_t count = 0U;
  const char *p = str;

  while ((*p != '\0') && (count < max_count))
  {
    float value = 0.0f;
    float scale = 0.1f;
    uint8_t negative = 0U;
    uint8_t has_digit = 0U;

    while ((*p == ',') || (*p == ' ') || (*p == '\t') || (*p == '\r'))
    {
      p++;
    }
    if (*p == '-') { negative = 1U; p++; }
    while ((*p >= '0') && (*p <= '9'))
    {
      value = value * 10.0f + (float)(*p - '0');
      p++;
      has_digit = 1U;
    }
    if (*p == '.')
    {
      p++;
      while ((*p >= '0') && (*p <= '9'))
      {
        value += (float)(*p - '0') * scale;
        scale *= 0.1f;
        p++;
        has_digit = 1U;
      }
    }
    if (has_digit == 0U) break;
    out[count++] = (negative != 0U) ? -value : value;
  }
  return count;
}

/* 逐字节接收；收到换行后解析并更新 PID 参数 */
static void VOFA_HandleByte(uint8_t byte)
{
  if ((byte == '\n') || (byte == '\r'))
  {
    if (g_vofa_rx_len > 0U)
    {
      float values[3];
      uint8_t count;

      g_vofa_rx_buf[g_vofa_rx_len] = '\0';
      count = VOFA_ParseFloats((const char *)g_vofa_rx_buf, values, 3U);
      if (count >= 3U)
      {
        Drive_SetPidGains(values[0], values[1], values[2]);
      }
      else if (count == 2U)
      {
        Drive_SetPidGains(values[0], values[1], Drive_GetDistanceKp());
      }
      else if (count == 1U)
      {
        Drive_SetPidGains(values[0], Drive_GetHeadingKd(), Drive_GetDistanceKp());
      }
      g_vofa_rx_len = 0U;
    }
  }
  else if (g_vofa_rx_len < (VOFA_RX_BUF_SIZE - 1U))
  {
    g_vofa_rx_buf[g_vofa_rx_len++] = byte;
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  CYZ_UART_RxCpltCallback(huart);
  Drive_UART_RxCpltCallback(huart);

  if (huart == &huart1)
  {
    VOFA_HandleByte(g_vofa_rx_byte);
    (void)HAL_UART_Receive_IT(&huart1, &g_vofa_rx_byte, 1U);
  }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  CAM_UART_RxEventCallback(huart, Size);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  CAM_UART_ErrorCallback(huart);
  CYZ_UART_ErrorCallback(huart);
  Drive_UART_ErrorCallback(huart);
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
