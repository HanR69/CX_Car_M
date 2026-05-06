#include "mode.h"  // 包含模式控制头文件

// 定义并创建mode_combined主题，用于发布系统控制模式信息
ORB_DEFINE(mode_combined, mode_combined_s);

// 定义模式数据变量，并初始化为零
static mode_combined_s mode_data = {0};

/**
 * 模式控制主函数
 * 功能：根据遥控器输入解析系统控制模式，并发布到模式主题
 * 参数：
 *   parameter - 线程参数（未使用）
 * 工作流程：
 *   1. 订阅遥控器数据主题
 *   2. 初始化并发布模式主题
 *   3. 循环读取遥控器数据，根据通道值设置系统控制模式
 */
void mode_main(void* parameter)
{
    // 订阅航模遥控器数据主题
    rt_uint32_t rc_sub;           // 遥控器数据订阅句柄
    rc_combined_s rc_raw = {0};   // 遥控器原始数据
    orb_subscribe(ORB_ID(rc_combined), &rc_sub);  // 订阅遥控器主题
    
    // 发布模式控制主题
    orb_advertise(ORB_ID(mode_combined), &mode_data);
    mode_data.control_mode = JWFX_MANUAL_MODE;  // 默认设置为手动模式
    
    // 主循环
    while(1)
    {
        // 检查是否有遥控器数据更新
        if (orb_check(&rc_sub, 10) == RT_EOK)
        {                                                                   
            // 获取最新的遥控器数据
            orb_copy(ORB_ID(rc_combined), &rc_raw);
            
            /* 控制模式选择（通道4 - 飞行模式切换开关）*/
            if(rc_raw.ch[4] <= 1200)  // 通道4值<=1200，切换到自动模式
            {
                mode_data.control_mode = JWFX_AUTO_MODE;  // 自动控制模式
            }
            else  // 通道4值>1200，切换回手动模式
            {
                mode_data.control_mode = JWFX_MANUAL_MODE;  // 手动控制模式
            }
            
            /* 照明灯开关控制（通道6 - 开关B）*/
            if(rc_raw.ch[6] >= 1800)  // 通道6值>=1800，打开照明灯
            {
                mode_data.led_key = ON;  // 照明灯开启
            }
            else  // 通道6值<1800，关闭照明灯
            {
                mode_data.led_key = OFF;  // 照明灯关闭
            }
            
            /* 电机电源控制（通道7 - 开关A）*/
            if(rc_raw.ch[7] >= 1800)  // 通道7值>=1800，电机断电
            {
                mode_data.motor_key = OFF;  // 电机断电
            }
            else  // 通道7值<1800，电机上电
            {
                mode_data.motor_key = ON;  // 电机通电
            }
            
            /* 云台X轴控制（通道10 - 开关G）*/
            if(rc_raw.ch[10] >= 1800)  // 通道10值>=1800，向右旋转
            {
                mode_data.x_status = DO_MAX;  // 右转
            }
            else if(rc_raw.ch[10] <= 1200)  // 通道10值<=1200，向左旋转
            {
                mode_data.x_status = DO_MIN;  // 左转
            }
            else  // 通道10值在1200-1800之间，停止旋转
            {
                mode_data.x_status = DO_MID;  // 停止X轴旋转
            }
            
            /* 云台Y轴控制（通道11 - 开关H）*/
            if(rc_raw.ch[11] >= 1800)  // 通道11值>=1800，向上旋转
            {
                mode_data.y_status = DO_MAX;  // 上转
            }
            else if(rc_raw.ch[11] <= 1200)  // 通道11值<=1200，向下旋转
            {
                mode_data.y_status = DO_MIN;  // 下转
            }
            else  // 通道11值在1200-1800之间，停止旋转
            {
                mode_data.y_status = DO_MID;  // 停止Y轴旋转
            }
            
            // 发布更新后的模式数据
            orb_publish(ORB_ID(mode_combined), &mode_data);
        }                    
    }
}
