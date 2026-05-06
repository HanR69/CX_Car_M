/* 参数管理模块
 * 本模块负责系统参数的存储、读取和管理
 * 参数存储在文件系统中的二进制文件，通过互斥锁保护多线程访问
 */

#include "paramer.h"  // 参数管理头文件
#include <dfs_posix.h>  // RT-Thread文件系统头文件

// 定义参数文件路径
#define PARAM_FILE_NAME "/param/param.bin"

static struct rt_mutex mtx;  // 互斥锁，保护参数访问的线程安全
static param_info_t param;   // 参数存储结构体

// 系统默认参数初始化
sys_param_t sys_param = {
    .board_init = 1,          // 板卡初始化标志，1表示已初始化
    .rc_channel = 12,        // 遥控器通道数
    .dz = 20,                // 死区大小，用于遥控器摇杆
    .min_rc = 1020,          // 遥控器最小PWM值
    .mid_rc = 1500,          // 遥控器中位PWM值
    .max_rc = 1980,          // 遥控器最大PWM值
    .dl = 0.09f,             // 距离系数，用于位置控制
    .max_rmp = 54.0f,        // 最大转速限制，单位可能是RPM
    .wheel_distance = 0.120f, // 轮距，机器人的轮子间距
    .one_ratio = 1.0f,       // 比例系数
};

/**
 * 从文件读取参数
 * 返回值：
 *   0  - 读取成功
 *  -1  - 文件打开失败
 *  -2  - 读取数据失败
 */
int32_t param_read(void)
{
    int fd = 0;      // 文件描述符
    int size = 0;    // 读取的字节数
    int ret = 0;     // 返回值
    
    // 获取互斥锁，确保线程安全
    rt_mutex_take(&mtx, RT_WAITING_FOREVER);
    
    // 以只读方式打开参数文件
    fd = open(PARAM_FILE_NAME, O_RDONLY);
    if (fd < 0) {
        close(fd);      // 关闭文件
        ret = -1;       // 文件打开失败
        goto exit;      // 跳转到退出处理
    }
    
    // 从文件读取参数到原始数据缓冲区
    size = read(fd, &param.raw_data, sizeof(sys_param_t));
    close(fd);  // 读取完成后关闭文件
    
    if (size < 0) {     // 读取失败
        ret = -2;
        goto exit;
    }
    
    // 将读取的参数从原始数据复制到系统参数结构
    memcpy(&sys_param, &param.board, sizeof(sys_param_t));
    ret = 0;  // 读取成功

exit:
    // 释放互斥锁
    rt_mutex_release(&mtx);
    return ret;
}

/**
 * 保存参数到文件
 * 返回值：
 *   0  - 保存成功
 *  -1  - 文件创建失败
 *  -2  - 写入数据失败
 */
int32_t param_save(void)
{
    int fd = 0;      // 文件描述符
    int size = 0;    // 写入的字节数
    int ret = 0;     // 返回值
    
    // 获取互斥锁，确保线程安全
    rt_mutex_take(&mtx, RT_WAITING_FOREVER);
    
    // 以读写方式打开文件，如果不存在则创建，如果存在则清空
    fd = open(PARAM_FILE_NAME, O_RDWR | O_CREAT | O_TRUNC, S_IRUSR | S_IWUSR);
    if (fd < 0) {
        ret = -1;  // 文件创建失败
        goto exit;
    }
    
    // 将系统参数复制到参数结构体
    memcpy(&param.board, &sys_param, sizeof(sys_param_t));
    
    // 将参数写入文件
    size = write(fd, &param.raw_data, sizeof(sys_param_t));
    close(fd);  // 写入完成后关闭文件
    
    if (size < 0) {  // 写入失败
        ret = -2;
        goto exit;
    }
    
    ret = 0;  // 保存成功

exit:
    // 释放互斥锁
    rt_mutex_release(&mtx);
    return ret;
}

/**
 * 保存参数值（封装函数）
 * 调用param_save()并检查结果
 */
void Param_Save_value(void)
{
    int result = 0;
    result = param_save();
    if (result != 0) {  // 保存失败
        rt_kprintf("save param err!");  // 输出错误信息
    }
}

/**
 * 读取参数值（封装函数）
 * 调用param_read()并检查结果
 */
void Param_Read_value(void)
{
    int result = 0;
    result = param_read();
    if (result != 0) {  // 读取失败
        rt_kprintf("read param err!");  // 输出错误信息
    }
}

/**
 * 重置参数为默认值
 * 将sys_param重置为默认值，然后保存到文件
 */
void Para_Reset(void)
{
    sys_param.board_init = 1;       // 板卡初始化标志
    sys_param.rc_channel = 12;     // 遥控器通道数
    sys_param.dz = 20;             // 死区大小
    sys_param.min_rc = 1020;       // 最小PWM值
    sys_param.mid_rc = 1500;       // 中位PWM值
    sys_param.max_rc = 1980;       // 最大PWM值
    sys_param.dl = 0.09f;          // 距离系数
    sys_param.max_rmp = 54.0f;     // 最大转速
    sys_param.wheel_distance = 0.122f;  // 轮距
    sys_param.one_ratio = 1.0f;    // 比例系数
    
    Param_Save_value();  // 保存重置后的参数
}

/**
 * 参数模块初始化
 * 1. 初始化互斥锁
 * 2. 检查并创建参数目录
 * 3. 读取参数文件，如果读取失败则重置为默认参数
 */
void Para_Init(void)
{
    // 初始化互斥锁
    rt_mutex_init(&mtx, "mtx", RT_IPC_FLAG_FIFO);
    
    // 检查参数目录是否存在
    DIR *dir;
    dir = opendir("/param");  // 尝试打开参数目录
    if (dir == RT_NULL) {  // 目录不存在
        int ret = 0;
        rt_kprintf("not find dir param\n");  // 输出信息
        
        // 创建参数目录
        ret = mkdir("/param", 0x777);  // 创建目录，权限777
        rt_kprintf("create dir param \n");
        
        if (ret < 0) {  // 目录创建失败
            rt_kprintf("create dir param err\n");
        }
    }
    closedir(dir);  // 关闭目录
    
    // 尝试读取参数文件
    int32_t result = param_read();
    if (result < 0) {  // 读取失败
        rt_kprintf("init read param err\n");
        Para_Reset();  // 重置为默认参数
    }
    
    // 检查板卡是否已初始化
    if (sys_param.board_init == 0) {  // 未初始化
        Para_Reset();  // 重置参数
    }
}
