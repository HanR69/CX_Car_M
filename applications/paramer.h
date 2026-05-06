#ifndef __PARAMER_H__  // 防止头文件被重复包含
#define __PARAMER_H__

#include "common.h"  // 包含通用定义和函数

#pragma pack(push)   // 保存当前结构体对齐设置
#pragma pack(1)      // 设置结构体为1字节对齐，防止编译器插入填充字节

// 系统参数结构体
// 该结构体定义了系统的各种配置参数
typedef struct
{
    uint8_t board_init;       // 板卡初始化标志，0:未初始化，1:已初始化
    uint8_t rc_channel;       // 遥控器通道数
    uint8_t dz;               // 遥控器死区阈值
    uint16_t min_rc;          // 遥控器最小PWM值
    uint16_t mid_rc;          // 遥控器中位PWM值
    uint16_t max_rc;          // 遥控器最大PWM值
    float dl;                 // 距离参数，用于控制计算
    float max_rmp;            // 最大转速限制(RPM)
    float wheel_distance;     // 轮距，单位：米
    float one_ratio;          // 传动比或比例系数
    
} sys_param_t;

// 参数信息联合体
// 用于以两种方式访问参数：字节数组或结构体字段
typedef union
{
    uint8_t raw_data[sizeof(sys_param_t)];  // 原始字节数组，用于文件读写
    
    struct
    {
        uint8_t board_init;       // 板卡初始化标志
        uint8_t rc_channel;       // 遥控器通道数
        uint8_t dz;               // 遥控器死区阈值
        uint16_t min_rc;          // 遥控器最小PWM值
        uint16_t mid_rc;          // 遥控器中位PWM值
        uint16_t max_rc;          // 遥控器最大PWM值
        float dl;                 // 距离参数
        float max_rmp;            // 最大转速限制
        float wheel_distance;     // 轮距
        float one_ratio;          // 比例系数
    } board;                      // 按字段访问的结构体
    
} param_info_t;

#pragma pack(pop)   // 恢复之前的结构体对齐设置

// 全局变量声明
extern sys_param_t sys_param;  // 系统参数全局变量
extern uint8_t sys_type;       // 系统类型全局变量

// 函数声明
void Param_Save_value(void);  // 保存参数到文件
void Para_Init(void);         // 参数模块初始化

#endif

