#ifndef __MANUAL_MODE_H__  // 防止头文件被重复包含
#define __MANUAL_MODE_H__

#include "common.h"  // 包含通用定义和函数

// 手动控制模式主线程函数声明
// 该函数实现手动控制模式下的遥控器数据处理和电机速度计算
// 包括遥控器通道值限制、归一化处理、差速控制算法和速度限制
// 参数：parameter - 线程参数
void manual_mode_main(void *parameter);

#endif
