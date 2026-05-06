/* 电调电机控制模块
 * 本模块实现了对电调电机的GPIO控制和状态管理
 * 包括电机方向控制和启停控制
 */

#include "esc_motor.h"  // 电调电机控制头文件

/**
 * 舵机GPIO控制函数
 * 功能：根据指定的电机ID和控制方向设置对应GPIO的输出状态
 * 参数：
 *   id: 电机标识，KEY1或KEY2
 *   cw_ccw: 控制方向，H_VALUE表示高电平（正转），L_VALUE表示低电平（反转）
 * 注意：该函数控制电机的旋转方向
 */
void servo_gpio_control(uint8_t id, uint8_t cw_ccw)
{
    if(id == KEY1)  // 控制第一个电机
    {
        if(cw_ccw == H_VALUE)  // 设置为高电平方向
        {
            rt_pin_write(E1_CW_CCW, PIN_LOW);  // 注意：这里是PIN_LOW，可能是硬件设计为低电平有效
        }
        else  // 设置为低电平方向
        {
            rt_pin_write(E1_CW_CCW, PIN_HIGH);
        }
    }
    else if(id == KEY2)  // 控制第二个电机
    {
        if(cw_ccw == H_VALUE)  // 设置为高电平方向
        {
            rt_pin_write(E2_CW_CCW, PIN_LOW);
        }
        else  // 设置为低电平方向
        {
            rt_pin_write(E2_CW_CCW, PIN_HIGH);
        }
    }
}

/**
 * 电调电机初始化函数
 * 功能：初始化控制电机的GPIO引脚，并设置初始方向
 * 工作流程：
 *   1. 设置E1_CW_CCW和E2_CW_CCW引脚为输出模式
 *   2. 设置KEY1电机为H_VALUE方向（正转）
 *   3. 设置KEY2电机为L_VALUE方向（反转）
 */
void esc_motor_Init(void)
{	 
    rt_pin_mode(E1_CW_CCW, PIN_MODE_OUTPUT);  // 设置引脚为输出模式
    rt_pin_mode(E2_CW_CCW, PIN_MODE_OUTPUT);
    
    // 初始化电机方向
    servo_gpio_control(KEY1, H_VALUE);  // KEY1电机设置为正转方向
    servo_gpio_control(KEY2, L_VALUE);  // KEY2电机设置为反转方向
}

/**
 * 电调电机主线程函数
 * 功能：根据控制模式中的LED和电机开关状态控制实际GPIO输出
 * 参数：
 *   parameter: 线程参数
 * 工作流程：
 *   1. 订阅控制模式主题
 *   2. 初始化电调电机GPIO
 *   3. 初始化模式控制数据
 *   4. 循环读取控制模式，根据LED和电机开关状态控制GPIO
 */
void esc_motor_main(void* parameter)
{
    // 订阅控制模式主题
    rt_uint32_t mode_sub;
    mode_combined_s mode_raw = {0};
    orb_subscribe(ORB_ID(mode_combined), &mode_sub);
    
    // 初始化电调电机
    esc_motor_Init();
    
    // 初始化模式控制数据
    mode_raw.led_key = OFF;   // LED默认关闭
    mode_raw.motor_key = ON;  // 电机默认开启
    
    // 主循环
    while(1)
    {
        // 检查并获取最新的控制模式
        if (orb_check(&mode_sub, 10) == RT_EOK) {            
            orb_copy(ORB_ID(mode_combined), &mode_raw);
        }
        
        /* LED控制（KEY1电机引脚用于LED控制）*/
        if(mode_raw.led_key == ON)  // LED开启
        {
            servo_gpio_control(KEY1, L_VALUE);  // 设置为L_VALUE
        }
        else  // LED关闭
        {
            servo_gpio_control(KEY1, H_VALUE);  // 设置为H_VALUE
        }
        
        /* 电机控制（KEY2电机引脚用于电机控制）*/
        if(mode_raw.motor_key == ON)  // 电机开启
        {
            servo_gpio_control(KEY2, L_VALUE);  // 设置为L_VALUE
        }
        else  // 电机关闭
        {
            servo_gpio_control(KEY2, H_VALUE);  // 设置为H_VALUE
        }
    }
}
