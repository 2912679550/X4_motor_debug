/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : Main program body
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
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
#include "can.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "X4_motor.h"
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

/* USER CODE BEGIN PV */


float target_rpm = 10.0f;
uint8_t left_sensor_state = 0;
uint8_t right_sensor_state = 0;

x4_motor_pid_param target_pid = {
    .I_KP = 0.1f,
    .I_KI = 0.01f,
    .S_KP = 0.2f,
    .S_KI = 0.02f,
    .P_KP = 0.3f,
    .P_KI = 0.03f,
    .P_KD = 0.001f
};
x4_motor_acc_param target_acc = {
    .pos_acc_up = 5000,
    .pos_acc_down = 5000,
    .speed_acc_up = 40000,
    .speed_acc_down = 40000
};



/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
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
  MX_CAN1_Init();
  /* USER CODE BEGIN 2 */
    // todo 2. 配置X4_Motor1参数
    X4_Motor1.id = 1;
    X4_Motor1.cmd = IDLE;
    X4_Motor1.max_t = 255;
    // todo 3. 配置CAN1报文�??
    CAN_TxHeaderTypeDef CAN1_TxHeader;
    uint32_t tx_mailbox;
    CAN1_TxHeader.StdId = 0x140 + X4_Motor1.id;
    CAN1_TxHeader.IDE = CAN_ID_STD;
    CAN1_TxHeader.RTR = CAN_RTR_DATA;
    CAN1_TxHeader.DLC = 0x8;
    int dir = 1;


  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
    while (1)
    {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
        // * 读取传感器状�?
        left_sensor_state = HAL_GPIO_ReadPin(I1_LEFT_GPIO_Port , I1_LEFT_Pin);
        right_sensor_state = HAL_GPIO_ReadPin(I2_RIGHT_GPIO_Port , I2_RIGHT_Pin);
        

        uint8_t can_data[8] = {0};
        can_data[0] = X4_IDLE; // 空闲命令
        switch(X4_Motor1.cmd)
        {
            case IDLE:
                HAL_CAN_AddTxMessage(&hcan1, &CAN1_TxHeader, can_data, &tx_mailbox);
                break;
            case SPEED_MODE:
                x4_set_speed_mode(&X4_Motor1 , target_rpm , 255);
                break;
            case POSITION_MODE:
                // TODO 位置模式控制逻辑
                break;
            case LOCK_MODE:
                can_data[0] = X4_LOCK_MODE; // 锁定命令
                HAL_CAN_AddTxMessage(&hcan1, &CAN1_TxHeader, can_data, &tx_mailbox);
                break;
            case READ_PID:
                // 先让电机停下
                HAL_CAN_AddTxMessage(&hcan1, &CAN1_TxHeader, can_data, &tx_mailbox);
                HAL_Delay(5);
                x4_read_pid_param(&X4_Motor1);
                X4_Motor1.cmd = IDLE;   // 切换回空闲状�??
                break;
            case READ_ACC:
                // 先让电机停下
                HAL_CAN_AddTxMessage(&hcan1, &CAN1_TxHeader, can_data, &tx_mailbox);
                HAL_Delay(5);
                x4_read_acc_param(&X4_Motor1);
                X4_Motor1.cmd = IDLE;   // 切换回空闲状�??
                break;
            case WRITE_ACC:
                // 先让电机停下
                HAL_CAN_AddTxMessage(&hcan1, &CAN1_TxHeader, can_data, &tx_mailbox);
                HAL_Delay(5);
                x4_write_acc_param_ram(&X4_Motor1 , &target_acc);
                X4_Motor1.cmd = IDLE;   // 切换回空闲状�??
                // 先让电机停下
                HAL_CAN_AddTxMessage(&hcan1, &CAN1_TxHeader, can_data, &tx_mailbox);
                HAL_Delay(5);
                x4_read_acc_param(&X4_Motor1);  // 读回确认
                break;
            case TEST_PLATFORM:
                // 测试平台专用
                // 默认初始运行 target_rpm * dir
                // 左侧传感器只�? dir 由正变负 
                // 右侧传感器只�? dir 由负变正
                if(left_sensor_state == GPIO_PIN_SET)
                {
                    dir = -1;
                }
                if(right_sensor_state == GPIO_PIN_SET)
                {
                    dir = 1;
                }
                x4_set_speed_mode(&X4_Motor1 , target_rpm * dir , 255);
                break;
            default:
                HAL_CAN_AddTxMessage(&hcan1, &CAN1_TxHeader, can_data, &tx_mailbox);
                break;
        }
        HAL_Delay(10);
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
  RCC_OscInitStruct.PLL.PLLM = 6;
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
