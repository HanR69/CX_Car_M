#ifndef __CLOUD_H
#define __CLOUD_H

#include "common.h"  // 包含通用定义和函数

/* SCS舵机协议指令定义 */
#define SCS_CMD_WRITE_DATA 0x03  // 写数据指令
#define HLS_ACC 41               // 加速度在内存表中的地址
#define SCSCL_GOAL_POSITION_L 42 // 目标位置低字节地址

/* 同步写指令 */
#define INST_SYNC_WRITE 0x83     // 同步写指令码

/* 云台舵机ID定义 */
#define SERVO_X_ID 1  // X轴（水平方向）舵机ID
#define SERVO_Y_ID 2  // Y轴（垂直方向）舵机ID

/* 舵机速度限制 */
#define SCS_MAX_SPEED 0  // 最大速度（0表示使用默认值或最大速度）

/* Y轴舵机（垂直方向）位置限制定义 */
#define SCS1_MIN_POSITION  306  // 垂直方向最小位置（向下转动的极限位置）
#define SCS1_MID_POSITION  511  // 垂直方向中间位置（水平位置）
#define SCS1_MAX_POSITION  716  // 垂直方向最大位置（向上转动的极限位置）

/* X轴舵机（水平方向）位置限制定义 */
#define SCS2_MIN_POSITION  409  // 水平方向最小位置（向左转动的极限位置）
#define SCS2_MID_POSITION  511  // 水平方向中间位置（正前方向）
#define SCS2_MAX_POSITION  570  // 水平方向最大位置（向右转动的极限位置）

/* 云台控制主线程函数声明 */
void cloud_main(void* parameter);

#endif
