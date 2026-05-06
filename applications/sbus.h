#ifndef __SBUS_H__  // 防止头文件被重复包含
#define __SBUS_H__

#include "common.h"  // 包含通用定义和函数

// SBUS使能引脚定义，使用RT-Thread的GET_PIN宏获取PC12引脚
#define SBUS_EN  GET_PIN(C, 12)
  
// 环形缓冲区大小定义
#define RING_BUFFER_SIZE	256

#pragma pack(push)   // 保存当前结构体对齐设置
#pragma pack(1)      // 设置结构体为1字节对齐，防止编译器插入填充字节

// 环形缓冲区结构体定义
// 用于存储接收到的SBUS数据，实现高效的数据缓存
typedef struct
{
	uint16_t head;           // 缓冲区头部指针，指向下一个写入位置
	uint16_t tail;           // 缓冲区尾部指针，指向下一个读取位置
	uint8_t buff[RING_BUFFER_SIZE];  // 缓冲区数组
} RING_BUFFER_Def;

// SBUS数据组合结构体
// 存储从SBUS接收机解析出的8个通道数据
typedef struct
{
	uint16_t ch[8];  // 8个通道的数据值，范围为1000-2000
} sbus_combined_s;

// 声明SBUS数据主题（通过ORB通信机制）
// ORB_DECLARE宏用于声明一个主题，其他模块可以订阅此主题获取SBUS数据
ORB_DECLARE(sbus_combined);

#pragma pack(pop)   // 恢复之前的结构体对齐设置

// 函数声明

/**
 * 获取丢帧数量
 * 返回值：SBUS接收过程中检测到的丢帧计数
 */
unsigned sbus_dropped_frames(void);

/**
 * SBUS输入处理函数
 * 从SBUS接收机读取并解析数据
 * 参数：
 *   values: 输出参数，解析出的通道值数组
 *   num_values: 输出参数，实际解析出的通道数量
 *   sbus_failsafe: 输出参数，失控保护标志位
 *   sbus_frame_drop: 输出参数，帧丢失标志位
 *   max_channels: 最大支持的通道数
 * 返回值：成功解析返回true，否则返回false
 */
bool sbus_input(uint16_t *values, 
                uint16_t *num_values, 
                bool *sbus_failsafe, 
		            bool *sbus_frame_drop, 
								uint16_t max_channels);

/**
 * 发送SBUS值到ORB系统
 * 解析SBUS数据并发布到ORB主题
 * 返回值：0表示成功发送，1表示失败
 */
uint8_t send_sbus_value(void);

/**
 * SBUS模块初始化函数
 * 初始化串口设备、环形缓冲区和相关变量
 * 返回值：0表示成功
 */
uint8_t sbus_init(void);

/**
 * SBUS主线程函数
 * 负责SBUS数据的接收、解析和发布
 * 参数：parameter - 线程参数
 */
void sbus_main(void* parameter);

#endif

