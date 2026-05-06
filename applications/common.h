/* 通用定义头文件
 * 本文件包含了系统中常用的数据结构、枚举、宏定义和函数声明
 * 为整个项目提供统一的基础定义
 */

#ifndef _COMMON_H_  // 防止头文件被重复包含
#define _COMMON_H_

// 标准C库头文件
#include "string.h"    // 字符串操作函数
#include <stdio.h>     // 标准输入输出
#include <stdbool.h>  // 布尔类型支持

// RT-Thread操作系统头文件
#include <rtthread.h>  // RT-Thread核心
#include <rthw.h>      // RT-Thread硬件相关
#include <rtdevice.h>  // RT-Thread设备驱动框架
#include <rtdef.h>     // RT-Thread定义
#include <drv_gpio.h>  // GPIO驱动

// STM32硬件相关
#include <board.h>     // 板级支持包
#include "stm32f1xx.h" // STM32F1系列芯片头文件

// 数学库
#include "math.h"      // 数学函数

// 项目自定义头文件
#include "paramer.h"   // 参数管理
#include "delay.h"     // 延时函数
#include "uorb.h"      // 发布-订阅通信机制

// 结构体对齐设置
#pragma pack(push)     // 保存当前对齐方式
#pragma pack(1)        // 设置为1字节对齐，避免编译器填充字节

/* 通用宏定义 */

// 将毫秒转换为系统时钟节拍数
#define MSEC_TO_TICKS(ms) ((ms) * RT_TICK_PER_SECOND / 1000)

// CAN发送超时时间定义（30毫秒）
#define STARRYIO_DTX_TIMEOUT MSEC_TO_TICKS(30)

// 设备ID定义
#define DEV_ZHU_ID 0x110     // 主设备ID
#define DEV_RGBLED_ID 0x117  // RGB LED设备ID

/* 枚举类型定义 */

// 动作状态枚举
typedef enum 
{
    DO_NULL = 0,  // 无动作
    DO_MIN = 1,   // 最小值/向左/向下动作
    DO_MID = 2,   // 中间值/停止
    DO_MAX = 3,   // 最大值/向右/向上动作
} DO_ACTION;

// 开关状态枚举
typedef enum 
{
    ON = 0,   // 开启
    OFF,      // 关闭
} _KEY;

// 设备状态枚举
typedef enum 
{
    ERR = 0,   // 错误
    OK,        // 正常
    WARNING,   // 警告
    ARM,       // 待命
    ARMED,     // 已就绪
} DEV_STATUS;

// 控制模式枚举
typedef enum 
{
    JWFX_MANUAL_MODE = 0,  // 手动控制模式
    JWFX_AUTO_MODE,        // 自动控制模式
} MODE_TYPE;

/* 数据结构体定义（通过uORB通信）*/

// 遥控器数据
typedef struct
{
    uint16_t ch[16];  // 16个通道的PWM值
} rc_combined_s;
ORB_DECLARE(rc_combined);  // 声明遥控器数据主题

// 控制模式数据
typedef struct
{ 	
    uint8_t control_mode;  // 当前控制模式
    uint8_t motor_key;     // 电机开关状态
    uint8_t led_key;       // LED开关状态
    uint8_t x_status;      // 云台X轴状态
    uint8_t y_status;      // 云台Y轴状态
} mode_combined_s;
ORB_DECLARE(mode_combined);  // 声明控制模式主题

// 手动控制模式数据
typedef struct
{ 	
    int16_t left_Velocity;   // 左侧电机速度
    int16_t right_Velocity;  // 右侧电机速度
} manual_mode_combined_s;
ORB_DECLARE(manual_mode_combined);  // 声明手动控制模式主题

// 自动控制模式数据
typedef struct
{ 	
    int16_t left_Velocity;   // 左侧电机速度
    int16_t right_Velocity;  // 右侧电机速度
} auto_mode_combined_s;
ORB_DECLARE(auto_mode_combined);  // 声明自动控制模式主题

// IMU传感器数据
typedef struct
{
    float accel_x;  // X轴加速度
    float accel_y;  // Y轴加速度
    float accel_z;  // Z轴加速度
    float gyro_x;   // X轴角速度
    float gyro_y;   // Y轴角速度
    float gyro_z;   // Z轴角速度
} imu_combined_s;
ORB_DECLARE(imu_combined);  // 声明IMU数据主题

// 差速控制数据
typedef struct
{
    float linearVelocity;   // 线速度
    float angularVelocity;  // 角速度
} differential_combined_s;
ORB_DECLARE(differential_combined);  // 声明差速控制数据主题

// IO列表数据（包含差速控制数据）
typedef struct
{
    differential_combined_s differential_data;  // 差速控制数据
} io_list_combined_s;
ORB_DECLARE(io_list_combined);  // 声明IO列表数据主题

// 角度数据
typedef struct
{ 	
    float angle;  // 角度值
} angle_combined_s;
ORB_DECLARE(angle_combined);  // 声明角度数据主题

// 系统检测状态数据
typedef struct
{	
    uint8_t rc;  // 遥控器状态
} check_combined_s;
ORB_DECLARE(check_combined);  // 声明系统检测状态主题

// RGB LED控制数据
typedef struct
{
    uint8_t head1;    // 帧头1
    uint8_t head2;    // 帧头2
    uint8_t length;   // 数据长度
    uint8_t id;       // 设备ID
    uint8_t r;        // 红色分量
    uint8_t g;        // 绿色分量
    uint8_t b;        // 蓝色分量
    uint16_t time;    // 闪烁时间
    uint8_t crc1;     // CRC校验1
    uint8_t crc2;     // CRC校验2
} rgb_combined_s;
ORB_DECLARE(rgb_combined);  // 声明RGB LED数据主题

// 赛格威电机数据
typedef struct
{
    uint8_t status;  // 电机状态
    int speed;       // 电机速度
} cybergear_combined_s;
ORB_DECLARE(cybergear_combined);  // 声明赛格威电机数据主题

// 恢复结构体对齐设置
#pragma pack(pop)

/* 运动控制相关宏定义 */

#define PI 3.1415926f  // 圆周率
// 计算轮子周长
#define PERIMETER (PI * sys_param.dl)
// 计算最大线速度
#define MAX_VEL (((sys_param.max_rmp / sys_param.one_ratio) * (PERIMETER)) / 60)
// 定义最大角速度
#define MAX_AMGLE_VEL 2.0f

#endif



