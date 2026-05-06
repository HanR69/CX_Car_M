/* 系统状态检测模块
 * 功能：检测遥控器和角度传感器的连接状态
 * 通过订阅相关数据主题，定期检查设备是否在线
 */

#include "check.h"  // 检测模块头文件

// 定义并创建check_combined主题，用于发布系统检测状态
ORB_DEFINE(check_combined, check_combined_s);

// 定义检测数据变量，初始化为零
static check_combined_s check_data = {0};

/**
 * 系统检测主函数
 * 功能：监测遥控器和角度传感器的连接状态
 * 参数：parameter - 线程参数（未使用）
 * 工作流程：
 *   1. 订阅遥控器数据主题
 *   2. 发布检测状态主题
 *   3. 循环检测遥控器数据更新，判断连接状态
 */
void check_main(void* parameter)
{
    rt_uint32_t rc_time;  // 时间记录变量，记录上次收到数据的时间

    // 订阅遥控器数据
    rt_uint32_t rc_sub;               // 遥控器数据订阅句柄
    rc_combined_s rc_raw = {0};       // 遥控器原始数据
    orb_subscribe(ORB_ID(rc_combined), &rc_sub);  // 订阅遥控器主题
    
    // 发布检测状态主题
    orb_advertise(ORB_ID(check_combined), &check_data);

    // 初始化时间戳
    rc_time = time_nowMs();    // 记录当前时间作为遥控器上次接收时间

    // 主检测循环
    while(1)
    {                        
        /* 遥控器连接状态检测 */
        if (orb_check(&rc_sub, 50) == RT_EOK) {  // 等待50ms检查是否有遥控器数据
            // 成功接收到遥控器数据
            orb_copy(ORB_ID(rc_combined), &rc_raw);  // 获取遥控器数据
            check_data.rc = OK;                     // 设置遥控器状态为正常
            rc_time = time_nowMs();                 // 更新遥控器最后接收时间
        }
        else {  // 没有接收到遥控器数据
            // 检查遥控器是否超时
            if((time_nowMs() - rc_time) >= 500) {  // 如果超过500ms没有收到数据
                check_data.rc = ERR;               // 设置遥控器状态为错误
                rc_time = time_nowMs();            // 更新时间戳，避免频繁状态切换
            }        
        }
        
        // 发布更新后的检测状态
        orb_publish(ORB_ID(check_combined), &check_data);
        
    }
}
