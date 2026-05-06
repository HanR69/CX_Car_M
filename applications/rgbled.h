#ifndef __RGBLED_H__  // 防止头文件被重复包含
#define __RGBLED_H__

#include "common.h"  // 包含通用定义和函数

// RGB LED主线程函数声明
// 该函数控制RGB LED的颜色和闪烁频率，根据系统状态（如遥控器连接状态）显示不同指示
// 参数：parameter - 线程参数
void rgbled_main(void *parameter);

#endif
