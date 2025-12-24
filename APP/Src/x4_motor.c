#include "X4_motor.h"
#include "can.h"
x4_motor X4_Motor1;
uint8_t X4_PID_INDEX[7] = {I_KP, I_KI, S_KP, S_KI, P_KP, P_KI, P_KD};
uint8_t X4_ACC_INDEX[4] = {POS_ACC_UP, POS_ACC_DOWN, SPEED_ACC_UP, SPEED_ACC_DOWN};

void x4_read_pid_param(x4_motor* motor){
    uint8_t can_data[8] = {0};
    can_data[0] = X4_READ_PID;
    for(int i = 0; i < 7; i++){
        can_data[1] = X4_PID_INDEX[i];
        x4_can1_transmit(motor->id, can_data);
        HAL_Delay(10); // 等待电机响应
    }
}

void x4_write_pid_param_ram(x4_motor* motor , x4_motor_pid_param* param){
    uint8_t can_data[8] = {0};
    can_data[0] = X4_WRITE_PID_RAM;
    float* param_array = (float*)param;
    for(int i = 0; i < 7; i++){
        can_data[1] = X4_PID_INDEX[i];
        float value = param_array[i];
        // 将float转换为32位表示, 存放于Data[4~7],其中7为最高位
        uint32_t* int_ptr = (uint32_t*)&value;
        can_data[4] = (uint8_t)(*int_ptr);
        can_data[5] = (uint8_t)(*int_ptr >> 8);
        can_data[6] = (uint8_t)(*int_ptr >> 16);
        can_data[7] = (uint8_t)(*int_ptr >> 24);
        x4_can1_transmit(motor->id, can_data);
        HAL_Delay(10); // 等待电机响应
    }
}

void x4_read_acc_param(x4_motor* motor){
    uint8_t can_data[8] = {0};
    can_data[0] = X4_READ_ACC;
    for(int i = 0; i < 4; i++){
        can_data[1] = X4_ACC_INDEX[i];
        x4_can1_transmit(motor->id, can_data);
        HAL_Delay(10); // 等待电机响应
    }
}

void x4_write_acc_param_ram(x4_motor* motor , x4_motor_acc_param* param){
    uint8_t can_data[8] = {0};
    can_data[0] = X4_WRITE_ACC;
    float* param_array = (float*)param;
    for(int i = 0; i < 4; i++){
        can_data[1] = X4_ACC_INDEX[i];
        float value = param_array[i];
        // 将float转换为32位表示, 存放于Data[4~7],其中7为最高位
        uint32_t* int_ptr = (uint32_t*)&value;
        can_data[4] = (uint8_t)(*int_ptr);
        can_data[5] = (uint8_t)(*int_ptr >> 8);
        can_data[6] = (uint8_t)(*int_ptr >> 16);
        can_data[7] = (uint8_t)(*int_ptr >> 24);
        x4_can1_transmit(motor->id, can_data);
        HAL_Delay(10); // 等待电机响应
    }
}


void x4_set_speed_mode(x4_motor * motor, float target_rpm, uint8_t max_torque)
{
    uint8_t can_data[8] = {0};
    can_data[0] = X4_SPEED_MODE;
    can_data[1] = motor->max_t;                                // 最大扭矩限制
    int32_t temp_rpm = (int32_t)(target_rpm * X4_RATIO * 100); // 转换为电机轴速度报文协议
    can_data[4] = (uint8_t)(temp_rpm);
    can_data[5] = (uint8_t)(temp_rpm >> 8);
    can_data[6] = (uint8_t)(temp_rpm >> 16);
    can_data[7] = (uint8_t)(temp_rpm >> 24);
    X4_Motor1.rpm = target_rpm;
    x4_can1_transmit(motor->id, can_data);
}



void x4_can1_transmit(int8_t id , uint8_t* data)
{
    CAN_TxHeaderTypeDef tx_header;
    uint32_t tx_mailbox;
    tx_header.StdId = 0x140 + id;
    tx_header.IDE = CAN_ID_STD;
    tx_header.RTR = CAN_RTR_DATA;
    tx_header.DLC = 0x8;
    HAL_CAN_AddTxMessage(&hcan1, &tx_header, data, &tx_mailbox);
}

