/* CAN1 设备驱动文件
 * 该文件实现了基于RT-Thread操作系统的CAN1通信功能
 * 包括CAN设备的初始化、数据发送、接收处理以及电机和云台控制
 */

#include "can1.h"  // 包含CAN1相关的头文件

// 定义全局变量和静态变量
static rt_device_t can1_dev;                       // CAN1设备句柄
struct rt_semaphore can1_tx_pack_sem;              // 发送完成信号量，用于同步发送操作
struct rt_semaphore can1_rx_pack_sem;              // 接收完成信号量，用于同步接收操作（当前未使用）
static rt_mutex_t can1_tx_mutex;                  // 发送互斥锁，保证发送操作的线程安全
struct rt_can_msg TxMessage = {0};                 // 全局发送消息结构体，用于暂存要发送的CAN消息

/**
 * @brief CAN发送完成回调函数
 * @param dev CAN设备句柄
 * @param buffer 发送数据缓冲区指针
 * @return 返回RT_EOK表示成功
 * @note 当CAN消息发送完成时，由RT-Thread内核自动调用此函数
 */
rt_err_t can1_tx_done(rt_device_t dev, void * buffer)
{
    rt_sem_release(&can1_tx_pack_sem);  // 释放发送完成信号量，通知发送函数发送已完成
    return RT_EOK;
}

/**
 * @brief CAN接收中断回调函数
 * @param dev CAN设备句柄
 * @param size 接收到的数据大小
 * @return 返回RT_EOK表示成功
 * @note 当CAN接收到数据时，由RT-Thread内核自动调用此函数（当前被注释，未启用）
 */
static rt_err_t can1_rx_ind(rt_device_t dev, rt_size_t size)
{    
    rt_sem_release(&can1_rx_pack_sem);  // 释放接收完成信号量，通知接收线程有新数据到达
    return RT_EOK;
}

/**
 * @brief CAN消息发送函数（内部使用）
 * @param msg 要发送的CAN消息结构体指针
 * @return 成功返回RT_EOK，失败返回错误码
 * @note 此函数封装了线程安全的CAN发送流程，包括互斥锁和信号量同步
 */
static rt_err_t can1_send(struct rt_can_msg *msg)
{
    rt_size_t bytes;
    
    // 获取发送互斥锁，如果超时则返回错误
    if (rt_mutex_take(can1_tx_mutex, STARRYIO_DTX_TIMEOUT) != RT_EOK) {
        return -RT_ERROR;
    }
    
    // 调用RT-Thread设备驱动接口发送CAN消息
    bytes = rt_device_write(can1_dev, 0, (const void *)msg, sizeof(struct rt_can_msg));
    if(bytes == 0){
        rt_mutex_release(can1_tx_mutex);  // 释放互斥锁
        return -RT_ERROR;                 // 发送失败返回错误
    }
    
    // 等待发送完成信号量，确保消息已成功发送到总线
    if (rt_sem_take(&can1_tx_pack_sem, STARRYIO_DTX_TIMEOUT) != RT_EOK) {
        rt_mutex_release(can1_tx_mutex);  // 释放互斥锁
        return -RT_EIO;                   // 等待超时返回IO错误
    }
    
    rt_mutex_release(can1_tx_mutex);      // 释放互斥锁
    return RT_EOK;                        // 发送成功
}

/**
 * @brief 发送CAN消息到指定电机
 * @param cmd CAN命令ID（高字节）
 * @param motor_num 电机编号（低字节，与cmd合并构成完整ID）
 * @param msg 要发送的数据缓冲区
 * @param len 数据长度（最多8字节）
 * @return 成功返回RT_EOK，失败返回-RT_ERROR
 * @note 此函数用于向特定电机发送CAN消息，ID由cmd和motor_num组合而成
 */
rt_err_t Can1_Send_Msg(uint16_t cmd, uint8_t motor_num, uint8_t* msg, uint8_t len)
{    
    uint16_t i = 0;
    TxMessage.id = cmd + motor_num;              // 设置标准CAN ID（命令+电机编号）
    TxMessage.ide = CAN_ID_STD;                  // 使用标准ID格式
    TxMessage.rtr = CAN_RTR_DATA;                // 设置为数据帧
    TxMessage.len = len;                         // 设置数据长度
    
    for(i = 0; i < len; i++)                     // 拷贝数据到发送缓冲区
        TxMessage.data[i] = msg[i];
    
    if(can1_send((struct rt_can_msg*)&TxMessage) == 0)  // 调用内部发送函数
    {
        return RT_EOK;                           // 发送成功
    }
    return -RT_ERROR;                            // 发送失败
}

/**
 * @brief 发送CAN消息到云台（PTZ）设备
 * @param id 云台设备的CAN ID
 * @param msg 要发送的数据缓冲区
 * @param len 数据长度
 * @return 成功返回RT_EOK，失败返回-RT_ERROR
 * @note 此函数专门用于向云台设备发送控制消息
 */
rt_err_t Can1_Send_Msg_To_ptz(uint16_t id, uint8_t* msg, uint8_t len)
{    
    uint16_t i = 0;
    TxMessage.id = id;                           // 设置云台设备CAN ID
    TxMessage.ide = CAN_ID_STD;                  // 使用标准ID格式
    TxMessage.rtr = CAN_RTR_DATA;                // 设置为数据帧
    TxMessage.len = len;                         // 设置数据长度
    
    for(i = 0; i < len; i++)                     // 拷贝数据到发送缓冲区
        TxMessage.data[i] = msg[i];
    
    if(can1_send((struct rt_can_msg*)&TxMessage) == 0)  // 调用内部发送函数
    {
        return RT_EOK;                           // 发送成功
    }
    return -RT_ERROR;                            // 发送失败
}

/**
 * @brief 发送云台角度控制命令
 * @param x X轴角度（水平方向）
 * @param y Y轴角度（垂直方向）
 * @note 此函数将浮点数角度转换为字节流并发送到云台设备
 */
void send_ptz(float x, float y)
{
    uint8_t buf[sizeof(can_angle_control_combined_s)];           // 定义临时缓冲区
    can_angle_control_combined_s rgbled;                          // 定义云台控制数据结构
    rgbled.x = x;                                                 // 设置X轴角度
    rgbled.y = y;                                                 // 设置Y轴角度
    memcpy(buf, (uint8_t*)&rgbled, sizeof(can_angle_control_combined_s));  // 将结构体拷贝到缓冲区
    Can1_Send_Msg_To_ptz(DEV_SERVO_ID, buf, sizeof(can_angle_control_combined_s));  // 发送到云台
}

/**
 * @brief 发送控制命令到所有电机
 * @param motor1_value 电机1的控制值（速度或位置）
 * @param motor2_value 电机2的控制值
 * @param motor3_value 电机3的控制值
 * @param motor4_value 电机4的控制值
 * @note 此函数将四个电机的控制值打包成8字节CAN消息发送
 *       控制值被拆分为高字节和低字节依次存放
 */
void send_ctl_all_motor(int16_t motor1_value, int16_t motor2_value, 
                        int16_t motor3_value, int16_t motor4_value)
{
    uint8_t buf_run[8] = {*((uint8_t *)&motor1_value), *((uint8_t *)&motor1_value + 1),  // 电机1低字节、高字节
                          *((uint8_t *)&motor2_value), *((uint8_t *)&motor2_value + 1),  // 电机2低字节、高字节
                          *((uint8_t *)&motor3_value), *((uint8_t *)&motor3_value + 1),  // 电机3低字节、高字节
                          *((uint8_t *)&motor4_value), *((uint8_t *)&motor4_value + 1)}; // 电机4低字节、高字节
    Can1_Send_Msg(0x281, 0, buf_run, 8);  // 使用命令0x281，电机编号0，发送8字节数据
}

/**
 * @brief CAN1主线程函数
 * @param parameter 线程参数（未使用）
 * @note 此函数是CAN1模块的主线程，负责：
 *       1. 初始化CAN1设备
 *       2. 订阅系统状态主题（模式、手动控制、自动控制）
 *       3. 循环读取控制模式并根据不同模式发送电机和云台控制命令
 */
void can1_main(void* parameter)
{
    rt_thread_t thread;                           // 定义线程句柄（当前未使用）
    
    // 订阅RGB主题（当前未使用，但保留订阅）
    rt_uint32_t rgb_sub;
    orb_subscribe(ORB_ID(rgb_combined), &rgb_sub);            
    rgb_combined_s rgb_raw = {0};                 // RGB数据原始值
    
    // 订阅控制模式主题
    rt_uint32_t mode_sub;
    mode_combined_s mode_raw = {0};               // 控制模式数据
    orb_subscribe(ORB_ID(mode_combined), &mode_sub);    
    
    // 订阅手动控制模式主题
    rt_uint32_t manual_mode_sub;
    manual_mode_combined_s manual_mode_raw = {0}; // 手动控制数据
    orb_subscribe(ORB_ID(manual_mode_combined), &manual_mode_sub);    
    
    // 订阅自动控制模式主题
    rt_uint32_t auto_mode_sub;
    auto_mode_combined_s auto_mode_raw = {0};     // 自动控制数据
    orb_subscribe(ORB_ID(auto_mode_combined), &auto_mode_sub);    
    
    // 查找CAN1设备
    can1_dev = rt_device_find("can1");
    if(can1_dev == RT_NULL)
    {
        rt_kprintf("can device %s not found!\r\n", "can1");  // 输出错误信息
    }
    
    // 初始化发送完成信号量
    rt_sem_init(&can1_tx_pack_sem, "tcan1", 0, RT_IPC_FLAG_FIFO);
    // 初始化接收完成信号量（当前被注释，未启用）
    // rt_sem_init(&can1_rx_pack_sem, "rcan2", 0, RT_IPC_FLAG_FIFO);
    
    // 创建发送互斥锁
    can1_tx_mutex = rt_mutex_create("can1_mtx", RT_IPC_FLAG_FIFO);
    if (can1_tx_mutex == RT_NULL) {
        rt_kprintf("create can1_tx mutex failed!\n");  // 输出错误信息
    }
    
    // 设置设备回调函数（接收回调被注释，未启用）
    // rt_device_set_rx_indicate(can1_dev, can1_rx_ind);
    rt_device_set_tx_complete(can1_dev, can1_tx_done);  // 设置发送完成回调
    
    // 打开CAN1设备，设置为中断发送和接收模式
    rt_device_open(can1_dev, RT_DEVICE_FLAG_INT_TX | RT_DEVICE_FLAG_INT_RX);
    rt_device_control(can1_dev, RT_CAN_CMD_SET_BAUD, (void*)CAN1MBaud);   // 设置波特率为1Mbps
    rt_device_control(can1_dev, RT_CAN_CMD_SET_MODE, (void*)RT_CAN_MODE_NORMAL);  // 设置为正常模式
    
    // 创建接收线程（当前被注释，未启用）
    /*
    thread = rt_thread_create("can1_rx", can1_rx_thread, RT_NULL, 1024, 5, 1);
    if (thread != RT_NULL)
    {
        rt_thread_startup(thread);
    }
    else
    {
        rt_kprintf("create can_rx thread failed!\n");
    }
    */
    
    // 初始化手动控制数据并停止所有电机
    manual_mode_raw.left_Velocity = 0; 
    manual_mode_raw.right_Velocity = 0;
    send_ctl_all_motor(0, 0, 0, 0);  // 发送停止命令
    
    rt_thread_delay(1000);  // 延时1秒，等待系统稳定
    
    static float Position[2];  // 云台位置数组，[0]为Y轴（水平），[1]为X轴（垂直）
    
    // 主循环
    while(1)
    {                        
        // 检查并读取控制模式主题
        if(orb_check(&mode_sub, 10) == RT_EOK) {        
            orb_copy(ORB_ID(mode_combined), &mode_raw);  // 拷贝最新模式数据                        
        }                
        
        // 根据控制模式发送电机控制命令
        if(mode_raw.control_mode == JWFX_MANUAL_MODE)  // 手动控制模式
        {
            if (orb_check(&manual_mode_sub, 0) == RT_EOK) {            
                orb_copy(ORB_ID(manual_mode_combined), &manual_mode_raw);  // 读取手动控制数据            
            }
            // 发送电机控制命令（四轮差速控制模型）
            send_ctl_all_motor(
                manual_mode_raw.left_Velocity,     // 左前电机
                -manual_mode_raw.right_Velocity,  // 右前电机（反向）
                -manual_mode_raw.right_Velocity,  // 右后电机（反向）
                manual_mode_raw.left_Velocity     // 左后电机
            );
        }
        else if(mode_raw.control_mode == JWFX_AUTO_MODE)  // 自动控制模式
        {
            if (orb_check(&auto_mode_sub, 0) == RT_EOK) {            
                orb_copy(ORB_ID(auto_mode_combined), &auto_mode_raw);  // 读取自动控制数据                
            }
            // 发送电机控制命令（与手动模式相同逻辑）
            send_ctl_all_motor(
                auto_mode_raw.left_Velocity,      // 左前电机
                -auto_mode_raw.right_Velocity,    // 右前电机（反向）
                -auto_mode_raw.right_Velocity,    // 右后电机（反向）
                auto_mode_raw.left_Velocity      // 左后电机
            );
        }
        
        // 处理云台控制（根据X轴状态）
        if(mode_raw.x_status == DO_MAX)  // X轴向右控制
        {
            // 右转
            Position[0] += 0.01;  // Y轴位置增加（水平右转）
            if(Position[0] >= Y_MAX_POSITION)  // 限制最大位置
            {
                Position[0] = Y_MAX_POSITION;
            }
        }
        else if(mode_raw.x_status == DO_MIN)  // X轴向左控制
        {
            // 左转
            Position[0] -= 0.01;  // Y轴位置减少（水平左转）
            if(Position[0] <= Y_MIN_POSITION)  // 限制最小位置
            {
                Position[0] = Y_MIN_POSITION;
            }
        }
        
        // 处理云台控制（根据Y轴状态）
        if(mode_raw.y_status == DO_MAX)  // Y轴向上控制
        {
            // 上转
            Position[1] += 0.01;  // X轴位置增加（垂直上转）
            if(Position[1] >= X_MAX_POSITION)  // 限制最大位置
            {
                Position[1] = X_MAX_POSITION;
            }
        }
        else if(mode_raw.y_status == DO_MIN)  // Y轴向下控制
        {
            // 下转
            Position[1] -= 0.01;  // X轴位置减少（垂直下转）
            if(Position[1] <= X_MIN_POSITION)  // 限制最小位置
            {
                Position[1] = X_MIN_POSITION;
            }                
        }
        
        // 发送云台位置命令
        send_ptz(Position[0], Position[1]);                            
    }
}