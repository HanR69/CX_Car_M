#include <board.h>               // 板级支持包头文件
#include <rtthread.h>            // RT-Thread操作系统头文件
#include <drv_gpio.h>            // GPIO驱动头文件
#ifndef RT_USING_NANO           // 如果不是nano版本
#include <rtdevice.h>            // 包含RT-Thread设备框架
#endif /* RT_USING_NANO */

// 包含各个功能模块的头文件
#include "sbus.h"                // SBUS遥控器模块
#include "mode.h"                // 模式控制模块
#include "manual_mode.h"         // 手动控制模块
#include "auto_mode.h"           // 自动控制模块
#include "io.h"                  // IO控制模块
#include "cloud.h"               // 云台控制模块
#include "check.h"               // 系统检测模块
#include "rgbled.h"              // RGB灯控制模块
#include "esc_motor.h"           // 电调电机控制模块
#include "can1.h"                // CAN1通信模块
#include "spi_flash.h"           // SPI Flash驱动
#include "spi_flash_sfud.h"      // SFUD Flash驱动框架
#include "drv_spi.h"             // SPI驱动
#include "dfs_fs.h"              // 文件系统头文件

/* SPI Flash初始化 */
#if defined(BSP_USING_SPI_FLASH)  // 如果定义了BSP_USING_SPI_FLASH
static int rt_hw_spi_flash_init(void)
{
    // 将SPI1总线上的CS引脚（PA4）挂载为SPI设备"spi10"
    rt_hw_spi_device_attach("spi1", "spi10", GET_PIN(A, 4));
    
    // 探测并初始化名为"flash0"的SPI Flash设备
    if (RT_NULL == rt_sfud_flash_probe("flash0", "spi10")) 
    {
        return -RT_ERROR;  // 初始化失败
    };
    return RT_EOK;  // 初始化成功
}
INIT_COMPONENT_EXPORT(rt_hw_spi_flash_init);  // 作为组件初始化，系统启动时自动执行
#endif

/* 文件系统挂载初始化 */
#if defined(RT_USING_SFUD)  // 如果使用了SFUD文件系统
int mnt_init(void)
{
    // 格式化Flash（被注释掉，实际使用时需要先格式化一次）
    // dfs_mkfs("elm","flash0");
    
    // 将Flash0挂载到根目录"/"上，使用ELM FatFs文件系统
    if(dfs_mount("flash0", "/", "elm", 0, 0) == 0) 
    {
        rt_kprintf("flash0 mount to /.\n");  // 挂载成功
        Para_Init();                         // 挂载成功后初始化参数
    }
    else
    {
        rt_kprintf("flash0 mount to / failed.\n");  // 挂载失败
    }
    
    return RT_EOK;
}
INIT_APP_EXPORT(mnt_init);  // 作为应用程序初始化，系统启动时自动执行
#endif

/* 主函数 - 系统入口点 */
int main(void)
{
    rt_thread_t tid = RT_NULL;  // 线程句柄
    
    /* 创建SBUS遥控器解析线程 */
    tid = rt_thread_create("sbus",          // 线程名
                           sbus_main,       // 线程入口函数
                           RT_NULL,         // 参数
                           1024,            // 栈大小
                           5,               // 线程优先级
                           1);              // 时间片
    if(tid != RT_NULL) rt_thread_startup(tid);  // 启动线程
    
    /* 创建IO控制线程 */
    tid = rt_thread_create("io",            // 线程名
                           io_main,         // 线程入口函数
                           RT_NULL,         // 参数
                           1024,            // 栈大小
                           6,               // 线程优先级
                           5);              // 时间片
    if(tid != RT_NULL) rt_thread_startup(tid);  // 启动线程
    
    /* 创建模式控制线程 */
    tid = rt_thread_create("mode",          // 线程名
                           mode_main,       // 线程入口函数
                           RT_NULL,         // 参数
                           1024,            // 栈大小
                           7,               // 线程优先级
                           5);              // 时间片
    if(tid != RT_NULL) rt_thread_startup(tid);  // 启动线程
    
    /* 创建系统检测线程 */
    tid = rt_thread_create("check",         // 线程名
                           check_main,      // 线程入口函数
                           RT_NULL,         // 参数
                           1024,            // 栈大小
                           8,               // 线程优先级
                           5);              // 时间片
    if(tid != RT_NULL) rt_thread_startup(tid);  // 启动线程
    
    /* 创建手动控制线程 */
    tid = rt_thread_create("manual",        // 线程名
                           manual_mode_main,// 线程入口函数
                           RT_NULL,         // 参数
                           1024,            // 栈大小
                           9,               // 线程优先级
                           5);              // 时间片
    if(tid != RT_NULL) rt_thread_startup(tid);  // 启动线程
    
    /* 创建自动控制线程 */
    tid = rt_thread_create("auto",          // 线程名
                           auto_mode_main,  // 线程入口函数
                           RT_NULL,         // 参数
                           1024,            // 栈大小
                           10,              // 线程优先级
                           5);              // 时间片
    if(tid != RT_NULL) rt_thread_startup(tid);  // 启动线程
    
    /* 创建CAN1通信线程 */
    tid = rt_thread_create("can1",          // 线程名
                           can1_main,       // 线程入口函数
                           RT_NULL,         // 参数
                           1024,            // 栈大小
                           11,              // 线程优先级
                           5);              // 时间片
    if(tid != RT_NULL) rt_thread_startup(tid);  // 启动线程
    
    /* 创建云台控制线程 */
    tid = rt_thread_create("cloud",         // 线程名
                           cloud_main,      // 线程入口函数
                           RT_NULL,         // 参数
                           1024,            // 栈大小
                           11,              // 线程优先级
                           5);              // 时间片
    if(tid != RT_NULL) rt_thread_startup(tid);  // 启动线程
    
    /* 创建电调电机控制线程 */
    tid = rt_thread_create("emotor",        // 线程名
                           esc_motor_main,  // 线程入口函数
                           RT_NULL,         // 参数
                           1024,            // 栈大小
                           12,              // 线程优先级
                           5);              // 时间片
    if(tid != RT_NULL) rt_thread_startup(tid);  // 启动线程
    
    return 0;  // 主函数返回
}
