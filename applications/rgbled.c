/* RGB LED控制模块
 * 本模块根据系统状态控制RGB LED的颜色和闪烁频率
 * 通过订阅check_combined主题获取系统检测状态，然后设置LED指示状态
 */

#include "rgbled.h"  // RGB LED控制头文件

// 定义并创建rgb_combined主题，用于发布RGB LED控制信息
ORB_DEFINE(rgb_combined, rgb_combined_s);

// 定义RGB LED数据变量，初始化为零
rgb_combined_s rgb_data = {0};

/**
 * RGB LED主线程函数
 * 功能：根据系统检测状态控制RGB LED的显示
 * 参数：
 *   parameter - 线程参数（未使用）
 * 工作流程：
 *   1. 订阅系统检测主题
 *   2. 初始化RGB LED数据并发布主题
 *   3. 循环读取检测状态，根据状态设置LED颜色和闪烁频率
 */
void rgbled_main(void *parameter)
{		
    // 订阅系统检测状态主题
    rt_uint32_t check_sub = 0;
    orb_subscribe(ORB_ID(check_combined), &check_sub);
    check_combined_s check_raw = {0};
    
    // 初始化RGB LED数据
    rgb_data.r = 0;     // 红色分量
    rgb_data.g = 0;     // 绿色分量
    rgb_data.b = 0;     // 蓝色分量
    rgb_data.time = 200; // 默认闪烁时间（毫秒）
    
    // 发布RGB LED主题
    orb_advertise(ORB_ID(rgb_combined), &rgb_data);
    
    // 主循环
    while(1)
    {
        // 检查并获取最新的系统检测状态
        if(orb_check(&check_sub, 10) == RT_EOK) {            
            orb_copy(ORB_ID(check_combined), &check_raw);            
        }
        
        /* 根据遥控器连接状态设置LED显示 */
        if(check_raw.rc == ERR)  // 遥控器连接异常
        {
            // 设置LED为黄色（红+绿），快速闪烁（100ms间隔）
            // 黄色通常表示警告或故障
            rgb_data.r = 255;   // 红色分量最大
            rgb_data.g = 255;   // 绿色分量最大
            rgb_data.b = 0;     // 蓝色分量关闭
            rgb_data.time = 100; // 快速闪烁（100毫秒间隔）
        }
        else  // 遥控器连接正常
        {
            // 设置LED为绿色，慢速闪烁（500ms间隔）
            // 绿色通常表示正常工作
            rgb_data.r = 0;     // 红色分量关闭
            rgb_data.g = 255;   // 绿色分量最大
            rgb_data.b = 0;     // 蓝色分量关闭
            rgb_data.time = 500; // 慢速闪烁（500毫秒间隔）
        }
        
        // 发布更新后的RGB LED数据
        orb_publish(ORB_ID(rgb_combined), &rgb_data);
        
        // 注意：循环中没有延时，会以最大速度运行
        // 实际应用中可能需要添加适当延时以降低CPU占用率
    }
}
