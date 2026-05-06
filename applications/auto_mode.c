/* 自动控制模式模块
 * 本模块实现了自动控制模式下的速度控制算法
 * 根据外部输入的线速度和角速度，通过差速模型计算机器人左右轮速度
 */

#include "auto_mode.h"  // 自动控制模式头文件

// 定义并创建auto_mode_combined主题，用于发布自动控制模式数据
ORB_DEFINE(auto_mode_combined, auto_mode_combined_s);
// 定义自动控制模式数据变量，初始化为零
static auto_mode_combined_s auto_mode_raw = {0};

/**
 * 自动控制模式计算函数
 * 功能：根据给定的线速度和角速度计算左右轮速度
 * 参数：
 *   linearVelocity: 期望的线速度（m/s），正值为前进，负值为后退
 *   angularVelocity: 期望的角速度（rad/s），正值为左转，负值为右转
 * 算法原理：
 *   1. 通过差速模型计算左右轮速度
 *   2. 对左右轮速度进行限制，确保不超过最大速度
 *   3. 如果角速度超过限制，等比例缩小线速度
 * 差速模型公式：
 *   leftVel = linearVelocity - (angularVelocity * wheel_distance) / 2.0
 *   rightVel = linearVelocity + (angularVelocity * wheel_distance) / 2.0
 */
void auto_mode(float linearVelocity, float angularVelocity)
{
    float leftVel, rightVel;  // 左右轮速度
    
    // 差速模型计算左右轮速度
    leftVel = linearVelocity - (angularVelocity * sys_param.wheel_distance) / 2.0;
    rightVel = linearVelocity + (angularVelocity * sys_param.wheel_distance) / 2.0;
    
    // 限制左右轮速度不超过最大速度
    if (fabs(leftVel) > MAX_VEL) {
        leftVel = copysign(MAX_VEL, leftVel);  // 保持符号
    }
    
    if (fabs(rightVel) > MAX_VEL) {
        rightVel = copysign(MAX_VEL, rightVel);  // 保持符号
    }
    
    // 如果角速度超过限制，等比例缩小线速度
    if (fabs(angularVelocity) > MAX_AMGLE_VEL) 
    {
        linearVelocity *= MAX_AMGLE_VEL / fabs(angularVelocity);
        // 重新计算左右轮速度
        leftVel = linearVelocity - (angularVelocity * sys_param.wheel_distance) / 2.0;
        rightVel = linearVelocity + (angularVelocity * sys_param.wheel_distance) / 2.0;
    }
    
    // 将速度转换为RPM值（3600为最大RPM值）
    auto_mode_raw.left_Velocity = (leftVel / MAX_VEL) * 3600;
    auto_mode_raw.right_Velocity = (rightVel / MAX_VEL) * 3600;
}

/**
 * 自动控制模式主线程函数
 * 功能：订阅控制模式和IO数据，在自动模式下计算机器人速度
 * 参数：
 *   parameter: 线程参数
 * 工作流程：
 *   1. 订阅控制模式和IO数据主题
 *   2. 初始化并发布自动控制模式主题
 *   3. 循环检查当前控制模式
 *   4. 如果是自动模式，从IO数据获取速度指令，计算并发布速度控制值
 */
void auto_mode_main(void *parameter)
{
    // 订阅控制模式主题
    rt_uint32_t mode_sub;
    mode_combined_s mode_raw = {0};
    orb_subscribe(ORB_ID(mode_combined), &mode_sub);
    
    // 订阅IO数据主题（包含差分控制数据）
    rt_uint32_t io_list_sub;
    io_list_combined_s io_list_raw = {0};
    orb_subscribe(ORB_ID(io_list_combined), &io_list_sub);
    
    // 发布自动控制模式主题
    orb_advertise(ORB_ID(auto_mode_combined), &auto_mode_raw);
    
    // 初始化速度值为0
    auto_mode_raw.left_Velocity = 0;
    auto_mode_raw.right_Velocity = 0;
    
    // 主循环
    while(1)
    {
        // 检查并获取最新的控制模式
        if (orb_check(&mode_sub, 10) == RT_EOK)
        {
            orb_copy(ORB_ID(mode_combined), &mode_raw);
        }
        
        // 检查并获取最新的IO数据
        if (orb_check(&io_list_sub, 0) == RT_EOK)
        {
            orb_copy(ORB_ID(io_list_combined), &io_list_raw);
        }
        
        // 如果是自动控制模式
        if(mode_raw.control_mode == JWFX_AUTO_MODE)
        {
            // 从IO数据中获取线速度和角速度，计算左右轮速度
            auto_mode(io_list_raw.differential_data.linearVelocity, io_list_raw.differential_data.angularVelocity);
            // 发布自动控制数据
            orb_publish(ORB_ID(auto_mode_combined), &auto_mode_raw);
        }
    }
}
