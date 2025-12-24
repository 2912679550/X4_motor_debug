/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    can.c
  * @brief   This file provides code for the configuration
  *          of the CAN instances.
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
#include "can.h"

/* USER CODE BEGIN 0 */
#include <string.h>
#include "x4_motor.h"

/* USER CODE END 0 */

CAN_HandleTypeDef hcan1;

/* CAN1 init function */
void MX_CAN1_Init(void)
{

  /* USER CODE BEGIN CAN1_Init 0 */

  /* USER CODE END CAN1_Init 0 */

  /* USER CODE BEGIN CAN1_Init 1 */

  /* USER CODE END CAN1_Init 1 */
  hcan1.Instance = CAN1;
  hcan1.Init.Prescaler = 3;
  hcan1.Init.Mode = CAN_MODE_NORMAL;
  hcan1.Init.SyncJumpWidth = CAN_SJW_1TQ;
  hcan1.Init.TimeSeg1 = CAN_BS1_9TQ;
  hcan1.Init.TimeSeg2 = CAN_BS2_4TQ;
  hcan1.Init.TimeTriggeredMode = DISABLE;
  hcan1.Init.AutoBusOff = ENABLE;
  hcan1.Init.AutoWakeUp = DISABLE;
  hcan1.Init.AutoRetransmission = DISABLE;
  hcan1.Init.ReceiveFifoLocked = DISABLE;
  hcan1.Init.TransmitFifoPriority = DISABLE;
  if (HAL_CAN_Init(&hcan1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN CAN1_Init 2 */
    CAN_FilterTypeDef sFilterConfig = {0};
    sFilterConfig.FilterActivation = ENABLE;
    sFilterConfig.FilterBank = 0;
    sFilterConfig.FilterFIFOAssignment = CAN_FILTER_FIFO1;
    sFilterConfig.FilterIdHigh = 0x0000;
    sFilterConfig.FilterIdLow = 0x0000;
    sFilterConfig.FilterMaskIdHigh = 0x0000;
    sFilterConfig.FilterMaskIdLow = 0x0000;
    sFilterConfig.FilterMode = CAN_FILTERMODE_IDMASK;
    sFilterConfig.FilterScale = CAN_FILTERSCALE_32BIT;
    sFilterConfig.SlaveStartFilterBank = 14;
    if (HAL_CAN_ConfigFilter(&hcan1, &sFilterConfig) != HAL_OK)
    {
        Error_Handler();
    }
    HAL_CAN_Start(&hcan1);
    HAL_CAN_ActivateNotification(&hcan1,  CAN_IT_RX_FIFO1_MSG_PENDING | CAN_IT_ERROR | CAN_IT_BUSOFF);
  /* USER CODE END CAN1_Init 2 */

}

void HAL_CAN_MspInit(CAN_HandleTypeDef* canHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspInit 0 */

  /* USER CODE END CAN1_MspInit 0 */
    /* CAN1 clock enable */
    __HAL_RCC_CAN1_CLK_ENABLE();

    __HAL_RCC_GPIOD_CLK_ENABLE();
    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX
    PD1     ------> CAN1_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF9_CAN1;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* CAN1 interrupt Init */
    HAL_NVIC_SetPriority(CAN1_RX0_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_SetPriority(CAN1_RX1_IRQn, 0, 0);
    HAL_NVIC_EnableIRQ(CAN1_RX1_IRQn);
  /* USER CODE BEGIN CAN1_MspInit 1 */

  /* USER CODE END CAN1_MspInit 1 */
  }
}

void HAL_CAN_MspDeInit(CAN_HandleTypeDef* canHandle)
{

  if(canHandle->Instance==CAN1)
  {
  /* USER CODE BEGIN CAN1_MspDeInit 0 */

  /* USER CODE END CAN1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_CAN1_CLK_DISABLE();

    /**CAN1 GPIO Configuration
    PD0     ------> CAN1_RX
    PD1     ------> CAN1_TX
    */
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_0|GPIO_PIN_1);

    /* CAN1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(CAN1_RX0_IRQn);
    HAL_NVIC_DisableIRQ(CAN1_RX1_IRQn);
  /* USER CODE BEGIN CAN1_MspDeInit 1 */

  /* USER CODE END CAN1_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */
void HAL_CAN_RxFifo1MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    uint8_t CAN1_RxData[8];
    // uint8_t CAN1_RxDataLen = 0;
    CAN_RxHeaderTypeDef CAN1_RxHeader;
    if (hcan->Instance != CAN1)
    {
        return;
    }

    HAL_CAN_GetRxMessage(hcan, CAN_RX_FIFO1, &CAN1_RxHeader, CAN1_RxData);
    if(CAN1_RxHeader.StdId == 0x240 + X4_Motor1.id)
    {    // 电机回传ID号偏移为240
        if(CAN1_RxData[0] == X4_READ_ACC){
            switch (CAN1_RxData[1])
            {
                // 回传数据为整�? , 从Data[4]�?�? , Data[7]为最高位
                // x4_motor_acc_param 中的数据类型也为uint32_t
                case POS_ACC_UP:
                    X4_Motor1.acc_param.pos_acc_up = (uint32_t)( (CAN1_RxData[4] << 0) | (CAN1_RxData[5] << 8) | (CAN1_RxData[6] << 16) | (CAN1_RxData[7] << 24) );
                    break;
                case POS_ACC_DOWN:
                    X4_Motor1.acc_param.pos_acc_down = (uint32_t)( (CAN1_RxData[4] << 0) | (CAN1_RxData[5] << 8) | (CAN1_RxData[6] << 16) | (CAN1_RxData[7] << 24) );
                    break;
                case SPEED_ACC_UP:
                    X4_Motor1.acc_param.speed_acc_up = (uint32_t)( (CAN1_RxData[4] << 0) | (CAN1_RxData[5] << 8) | (CAN1_RxData[6] << 16) | (CAN1_RxData[7] << 24) );
                    break;
                case SPEED_ACC_DOWN:
                    X4_Motor1.acc_param.speed_acc_down = (uint32_t)( (CAN1_RxData[4] << 0) | (CAN1_RxData[5] << 8) | (CAN1_RxData[6] << 16) | (CAN1_RxData[7] << 24) );
                    break;
                default:
                    break;
            }
        }
        else if (CAN1_RxData[0] == X4_READ_PID)
        {
            switch (CAN1_RxData[1])
            {
            // 回传数据为浮点数 , 从Data[4]�?�? , Data[7]为最高位
            case I_KP:
                memcpy(&X4_Motor1.pid_param.I_KP, &CAN1_RxData[4], sizeof(float));
                break;
            case I_KI:
                memcpy(&X4_Motor1.pid_param.I_KI, &CAN1_RxData[4], sizeof(float));
                break;
            case S_KP:
                memcpy(&X4_Motor1.pid_param.S_KP, &CAN1_RxData[4], sizeof(float));
                break;
            case S_KI:
                memcpy(&X4_Motor1.pid_param.S_KI, &CAN1_RxData[4], sizeof(float));
                break;
            case P_KP:
                memcpy(&X4_Motor1.pid_param.P_KP, &CAN1_RxData[4], sizeof(float));
                break;
            case P_KI:
                memcpy(&X4_Motor1.pid_param.P_KI, &CAN1_RxData[4], sizeof(float));
                break;
            case P_KD:
                memcpy(&X4_Motor1.pid_param.P_KD, &CAN1_RxData[4], sizeof(float));
                break;
            default:
                break;
            }
        }
    }
    
    // 其他ID的报文可以在这里继续添加处理逻辑
}

/* USER CODE END 1 */
