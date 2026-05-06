/* 手动控制模式模块
 * 本模块实现了手动控制模式下的遥控器数据处理和电机速度计算
 * 包括遥控器通道值限制、归一化处理和差速控制算法
 */

#include "manual_mode.h"  // 手动控制模式头文件

// 定义并创建manual_mode_combined主题，用于发布手动控制模式数据
ORB_DEFINE(manual_mode_combined, manual_mode_combined_s);
// 定义手动控制模式数据变量，初始化为零
static manual_mode_combined_s manual_mode_raw = {0};

/**
 * 遥控器通道值限制函数
 * 功能：将遥控器通道值限制在有效范围内，并处理死区
 * 参数：
 *   rc: 原始遥控器通道值（PWM值，通常1000-2000）
 * 返回值：处理后的通道值
 * 处理逻辑：
 *   1. 0值处理为1500（中位）
 *   2. 超出范围的值限制在min_rc和max_rc之间
 *   3. 在死区范围内的值处理为1500（中位）
 *   4. 其他值保持原样
 */
uint16_t rc_limit(uint16_t rc)
{
    uint16_t data = 0;
    
    if(rc == 0)  // 零值特殊处理
    {
        data = 1500;  // 设为中位值
    }
    else if(rc < sys_param.min_rc)  // 低于最小值
    {
        data = sys_param.min_rc;  // 限制为最小值
    }
    else if(rc > sys_param.max_rc)  // 高于最大值
    {
        data = sys_param.max_rc;  // 限制为最大值
    }
    else if((rc < (sys_param.mid_rc + sys_param.dz)) && 
            (rc > (sys_param.mid_rc - sys_param.dz)))  // 在死区范围内
    {
        data = 1500;  // 设为中位值，消除抖动
    }
    else  // 正常范围内的值
    {
        data = rc;  // 保持原值
    }
    
    return data;
}

/**
 * 归一化函数
 * 功能：将PWM值归一化到[-0.5, 0.5]范围
 * 参数：
 *   value: 原始遥控器通道值
 * 返回值：归一化后的浮点数
 * 计算逻辑：
 *   1. 对输入值进行范围限制
 *   2. 将PWM值映射到[0,1]范围
 *   3. 将[0,1]范围转换为[-0.5,0.5]范围
 *   4. 0.5对应0值
 */
float normalize(uint16_t value)
{
    float norm = 0.0f;
    uint16_t rc_temp = rc_limit(value);  // 先进行范围限制
    
    if(rc_temp == 0)  // 零值处理
    {
        norm = 0;
    }
    else
    {
        // 将PWM值映射到[0,1]范围
        norm = (((float)rc_temp - sys_param.min_rc) / (sys_param.max_rc - sys_param.min_rc));
    }
    
    // 将[0,1]范围转换为[-0.5,0.5]范围
    if(norm > 0.5f)  // 大于0.5的部分转为正
    {
        norm = norm - 0.5f;
    }
    else if(norm < 0.5f)  // 小于0.5的部分转为负
    {
        norm = -(0.5f - fabs(norm));
    }
    else  // 正好0.5对应0
    {
        norm = 0;
    }
    
    return norm;
}

/**
 * 手动控制模式计算函数
 * 功能：根据线速度和角速度摇杆通道值计算左右轮速度
 * 参数：
 *   rc_liner: 线速度控制通道值（前后摇杆）
 *   rc_angular: 角速度控制通道值（左右摇杆）
 * 算法原理：
 *   1. 将通道值归一化
 *   2. 计算期望的线速度和角速度
 *   3. 通过差速模型计算左右轮速度
 *   4. 对速度进行限制，确保不超过最大值
 * 差速模型公式：
 *   leftVel = linearVelocity - (angularVelocity * wheel_distance) / 2.0
 *   rightVel = linearVelocity + (angularVelocity * wheel_distance) / 2.0
 */
void manul_mode(uint16_t rc_liner, uint16_t rc_angular)
{
    float linearVelocity = 0, angularVelocity = 0;  // 线速度和角速度
    float leftVel, rightVel;  // 左右轮速度
    
    // 计算线速度（前后摇杆控制）
    // normalize返回值范围[-0.5,0.5]，乘以2得到[-1,1]，再乘以最大速度
    linearVelocity = -normalize(rc_liner) * 2 * MAX_VEL;
    
    // 计算角速度（左右摇杆控制）
    angularVelocity = normalize(rc_angular) * 2 * MAX_AMGLE_VEL;
    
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
    manual_mode_raw.left_Velocity = (leftVel / MAX_VEL) * 3600;
    manual_mode_raw.right_Velocity = (rightVel / MAX_VEL) * 3600;
}

/**
 * 手动控制模式主线程函数
 * 功能：订阅控制模式和遥控器数据，在手动模式下计算机器人速度
 * 参数：
 *   parameter: 线程参数
 * 工作流程：
 *   1. 订阅控制模式和遥控器数据主题
 *   2. 初始化并发布手动控制模式主题
 *   3. 循环检查当前控制模式
 *   4. 如果是手动模式，计算并发布速度控制值
 */
void manual_mode_main(void *parameter)
{
    // 订阅控制模式主题
    rt_uint32_t mode_sub;
    mode_combined_s mode_raw = {0};
    orb_subscribe(ORB_ID(mode_combined), &mode_sub);
    
    // 订阅遥控器数据主题
    rt_uint32_t rc_sub;
    rc_combined_s rc_raw = {0};
    orb_subscribe(ORB_ID(rc_combined), &rc_sub);
    
    // 发布手动控制模式主题
    orb_advertise(ORB_ID(manual_mode_combined), &manual_mode_raw);
    
    // 初始化速度值为0
    manual_mode_raw.left_Velocity = 0;
    manual_mode_raw.right_Velocity = 0;
    
    // 主循环
    while(1)
    {
        // 检查并获取最新的控制模式
        if (orb_check(&mode_sub, 5) == RT_EOK)
        {
            orb_copy(ORB_ID(mode_combined), &mode_raw);
        }
        
        // 检查并获取最新的遥控器数据
        if (orb_check(&rc_sub, 0) == RT_EOK)
        {
            orb_copy(ORB_ID(rc_combined), &rc_raw);
        }
        
        // 如果是手动控制模式
        if(mode_raw.control_mode == JWFX_MANUAL_MODE)
        {
            // 使用通道2（前后）和通道0（左右）控制机器人
            manul_mode(rc_raw.ch[2], rc_raw.ch[0]);
            // 发布手动控制数据
            orb_publish(ORB_ID(manual_mode_combined), &manual_mode_raw);
        }
    }
}
