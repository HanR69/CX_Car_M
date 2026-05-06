#ifndef __CAN1_H__        // 防止头文件被重复包含
#define __CAN1_H__

#include "common.h"       // 包含通用头文件

#pragma pack(push)        // 保存当前结构体对齐方式
#pragma pack(1)           // 设置结构体按1字节对齐，避免编译器自动填充

// 设备ID定义
#define DEV_SERVO_ID 0x11  // 云台设备的CAN ID

// X轴（垂直方向）角度限制定义
#define X_MIN_POSITION  2.356    // 垂直方向最小角度（向下转动的极限位置）
#define X_MID_POSITION  3.141    // 垂直方向中间角度（水平位置）
#define X_MAX_POSITION  3.927    // 垂直方向最大角度（向上转动的极限位置）

// Y轴（水平方向）角度限制定义
#define Y_MIN_POSITION  2.094    // 水平方向最小角度（向左转动的极限位置）
#define Y_MID_POSITION  3.141    // 水平方向中间角度（正前方向）
#define Y_MAX_POSITION  4.188    // 水平方向最大角度（向右转动的极限位置）

// 云台角度控制数据结构体
typedef struct
{
    float x;  // X轴角度（垂直方向，弧度制）
    float y;  // Y轴角度（水平方向，弧度制）
} can_angle_control_combined_s;

#pragma pack(pop)         // 恢复之前保存的结构体对齐方式

// 函数声明
void can1_main(void* parameter);  // CAN1主线程函数声明

#endif
