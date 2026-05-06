#ifndef __CHECK_H__  // 防止头文件被重复包含
#define __CHECK_H__

#include "common.h"  // 包含系统通用定义和数据结构

// 系统状态检测模块主函数声明
// 该模块用于监控系统各部件（如遥控器、传感器等）的连接状态
// 参数：parameter - 线程参数指针
void check_main(void* parameter);

#endif
