/* 电调电机控制模块头文件
 * 本文件定义了电调电机控制的相关宏、引脚和函数声明
 */

#ifndef __ESC_MOTOR_H
#define __ESC_MOTOR_H

#include "common.h"  // 包含通用定义和函数

/* 电机标识定义
 * KEY1: 第一个电机/设备
 * KEY2: 第二个电机/设备
 */
#define KEY1 1
#define KEY2 2

/* 电机控制引脚定义
 * 使用RT-Thread的GET_PIN宏获取引脚编号
 * E1_CW_CCW: 电机1方向控制引脚（PA2）
 * E2_CW_CCW: 电机2方向控制引脚（PA3）
 */
#define E1_CW_CCW  GET_PIN(A, 2)
#define E2_CW_CCW  GET_PIN(A, 3)

/* 电机控制电平定义
 * L_VALUE: 低电平（0）
 * H_VALUE: 高电平（1）
 * 注意：实际控制逻辑可能需要根据硬件设计调整
 */
#define L_VALUE 0
#define H_VALUE 1

/* 电调电机主线程函数声明
 * 功能：根据控制模式控制电机的方向和启停
 * 参数：parameter - 线程参数
 */
void esc_motor_main(void* parameter);

#endif
