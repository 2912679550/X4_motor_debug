# X4电机调试控制

## 251224

使用大疆A型板完成搭建初版Demo, 支持读取与写入电机PID以及加减速度值, 同时提供了与测试平台的传感器接口.

调试时开启Debug控制指令: 

```c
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
```
