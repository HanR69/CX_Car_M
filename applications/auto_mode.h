#ifndef __AUTO_MODE_H__  // 防止头文件被重复包含
#define __AUTO_MODE_H__

#include "common.h"  // 包含通用定义和函数

// 自动控制模式主线程函数声明
// 该函数实现自动控制模式下的速度控制算法
// 根据外部输入的线速度和角速度，通过差速模型计算左右轮速度
// 参数：parameter - 线程参数
void auto_mode_main(void *parameter);

#endif
