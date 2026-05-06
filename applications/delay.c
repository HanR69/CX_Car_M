/* 延时模块
 * 本模块提供高精度的时间获取功能，基于SysTick定时器和RT-Thread系统时钟
 * 支持微秒和毫秒级别的时间戳获取
 */

#include <rtthread.h>  // RT-Thread操作系统头文件
#include "delay.h"     // 延时模块头文件

// 全局延时时间结构体变量
// 用于存储系统时间基准和计时相关的参数
DELAY_TIME_Def _delay_t;

/**
 * 获取当前系统时间的微秒计数
 * 返回值：自系统启动以来的微秒数
 * 计算原理：
 *   - msPeriod：已过去的完整SysTick中断周期数
 *   - 每个SysTick中断周期为msPerPeriod毫秒
 *   - SysTick->LOAD - SysTick->VAL：计算当前周期内已过去的时间
 *   - 除以ticksPerUs转换为微秒
 */
uint64_t time_nowUs(void)
{
    return _delay_t.msPeriod * (uint64_t)1000 + (SysTick->LOAD - SysTick->VAL) / _delay_t.ticksPerUs;
}

/**
 * 获取当前系统时间的毫秒计数
 * 返回值：自系统启动以来的毫秒数
 * 计算原理：
 *   - msPeriod：已过去的完整SysTick中断周期数
 *   - 每个SysTick中断周期为msPerPeriod毫秒
 *   - SysTick->LOAD - SysTick->VAL：计算当前周期内已过去的时间
 *   - 除以ticksPerMs转换为毫秒
 */
uint32_t time_nowMs(void)
{
    return _delay_t.msPeriod + (SysTick->LOAD - SysTick->VAL) / _delay_t.ticksPerMs;
}

/**
 * 设备延时模块初始化
 * 初始化系统时间基准参数：
 *   - msPeriod：SysTick中断计数，每次中断增加msPerPeriod毫秒
 *   - ticksPerUs：每微秒对应的SysTick计数值
 *   - ticksPerMs：每毫秒对应的SysTick计数值
 *   - msPerPeriod：每个SysTick中断周期对应的毫秒数
 * 注意：HAL_RCC_GetHCLKFreq()返回的是HCLK时钟频率
 * 代码中将HCLK频率除以72，假设为系统时钟频率，然后计算出每微秒和每毫秒的计数值
 */
void device_delay_init(void)
{
    _delay_t.msPeriod = 0;  // 初始化SysTick中断计数为0
    // 计算每微秒对应的计数值
    _delay_t.ticksPerUs = HAL_RCC_GetHCLKFreq()/72 / 1e6;
    // 计算每毫秒对应的计数值
    _delay_t.ticksPerMs = HAL_RCC_GetHCLKFreq()/72 / 1e3;
    // 计算每个SysTick中断周期的毫秒数
    _delay_t.msPerPeriod = 1000/RT_TICK_PER_SECOND;
}
