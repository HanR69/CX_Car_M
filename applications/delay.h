#ifndef __DELAY_H__  // 防止头文件被重复包含
#define __DELAY_H__

#include <stm32f1xx.h>  // STM32F1系列MCU标准外设库
#include "rtdef.h"      // RT-Thread内核定义文件

// 延时时间结构体定义
// 用于存储系统时间基准和计时相关的参数
typedef struct 
{
    volatile uint32_t msPeriod;   // SysTick中断周期计数（累加值），volatile防止编译器优化
    uint32_t ticksPerUs;          // 每微秒对应的SysTick计数值
    uint32_t ticksPerMs;          // 每毫秒对应的SysTick计数值
    uint32_t msPerPeriod;         // 每个SysTick中断周期对应的毫秒数
} DELAY_TIME_Def;

// 函数声明
void device_delay_init(void);     // 设备延时初始化函数
uint64_t time_nowUs(void);        // 获取当前微秒级时间戳
uint32_t time_nowMs(void);        // 获取当前毫秒级时间戳

// 外部变量声明
extern DELAY_TIME_Def _delay_t;   // 全局延时时间结构体


#endif

