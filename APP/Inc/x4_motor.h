// 用于定义X4 电机的结构体与控制头文件
#ifndef X4_MOTOR_H
#define X4_MOTOR_H
#include "main.h"

#define X4_RATIO 36.0f // X4电机齿轮比

// ! 电机CAN报文协议:
// 发送标识符: 0x140 + 电机ID(1~32)
// 电机回复标识符: 0x240 + 电机ID(1~32)
// 数据帧 标准帧 DLC: 8


// * =================== 基本控制命令 ===================
#define X4_IDLE            0x80  // 空闲命令
#define X4_SPEED_MODE     0xA2  // 速度模式命令
#define X4_POSITION_MODE  0xA4  // 位置模式命令
#define X4_LOCK_MODE      0x81  // 锁定模式命令

// ! 接收数据报文Data[0]位ID
// * =================== PID 参数相关 ===================
// PID 控制时 Data[1]表示参数索引, Data[4 ~ 7]表示参数值(float类型, 7为高位)
#define X4_READ_PID         0x30  // 读取PID参数命令
#define X4_WRITE_PID_RAM    0x31  // 写入PID参数命令 , 掉电不保存
#define X4_WRITE_PID_ROM    0x32  // 写入PID参数命令 , 掉电保存
typedef enum
{
    I_KP = 1,
    I_KI = 2,
    S_KP = 4,
    S_KI = 5,
    P_KP = 7,
    P_KI = 8,
    P_KD = 9,
}X4_READ_PID_INDEX;
extern uint8_t X4_PID_INDEX[7];
typedef struct 
{
    float I_KP;           // 电流环比例系数
    float I_KI;           // 电流环积分系数
    float S_KP;           // 速度环比例系数
    float S_KI;           // 速度环积分系数
    float P_KP;           // 位置环比例系数
    float P_KI;           // 位置环积分系数
    float P_KD;           // 位置环微分系数
}x4_motor_pid_param;

// * =================== 控制规划加减速 ===================
// 加速度数据Accel 为 uint32_t 类型，单位 1dps/s，参数范围 100-60000
#define X4_READ_ACC         0x42  // 读取加减速参数命令
#define X4_WRITE_ACC        0x43  // 写入加减速参数命令 , 掉电不保存
typedef enum
{
    POS_ACC_UP = 0,
    POS_ACC_DOWN = 1,
    SPEED_ACC_UP = 2,
    SPEED_ACC_DOWN = 3,
}X4_READ_ACC_INDEX;
extern uint8_t X4_ACC_INDEX[4];
typedef struct{
    uint32_t pos_acc_up;     // 位置规划加速度
    uint32_t pos_acc_down;   // 位置规划减速度
    uint32_t speed_acc_up;   // 速度规划加速度
    uint32_t speed_acc_down; // 速度规划减速度
}x4_motor_acc_param;


// !  =================== 结构体控制逻辑 ===================
typedef enum X4_MOTOR_CMD
{
    IDLE = 0,                // 空闲状态
    SPEED_MODE = 1,          // 速度模式
    POSITION_MODE = 2,       // 位置模式
    LOCK_MODE = 3,           // 锁定模式
    READ_PID = 4,            // 读取PID参数
    WRITE_PID_RAM = 5,       // 写入PID参数到RAM
    WRITE_PID_ROM = 6,       // 写入PID参数到ROM
    READ_ACC = 7,            // 读取加减速参数
    WRITE_ACC = 8,           // 写入加减速参数
    TEST_PLATFORM = 9        // 测试平台专用命令
} X4_MOTOR_CMD;

typedef struct{
    uint8_t id;               // 电机ID
    x4_motor_pid_param pid_param;   // PID参数
    x4_motor_acc_param acc_param;   // 加减速参数
    float rpm;              // 目标速度
    uint8_t max_t;     // 最大扭矩限制
    uint8_t cmd;     // 控制命令
} x4_motor;

extern x4_motor X4_Motor1;

void x4_read_pid_param(x4_motor* motor);
void x4_write_pid_param_ram(x4_motor* motor , x4_motor_pid_param* param);
void x4_read_acc_param(x4_motor* motor);
void x4_write_acc_param_ram(x4_motor* motor , x4_motor_acc_param* param);

void x4_set_speed_mode(x4_motor* motor , float target_rpm , uint8_t max_torque);
void x4_can1_transmit(int8_t id , uint8_t* data);
#endif




