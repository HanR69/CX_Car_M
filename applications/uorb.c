#include "uorb.h"    // uORB头文件
#include "stdio.h"   // 标准输入输出
#include "string.h"  // 字符串处理
#include <rthw.h>    // RT-Thread硬件相关

/**
  * @brief  发布一个ORB主题
  * @param  *node: ORB节点指针
  * @param  *structure: 原始数据指针
  * @retval RT_EOK表示成功，RT_ERROR表示失败
  * @note   此函数分配主题数据的内存，并设置发布者为当前线程
  */
rt_err_t orb_advertise(orb_node *node, void *structure)
{
    // 检查是否已分配数据内存
    if(node->orb_data == RT_NULL)
    {
        // 分配指定大小的内存
        node->orb_data = rt_malloc(node->size);
        // 设置发布者为当前线程
        node->advertiser = rt_thread_self();
        // 初始化订阅者链表为空
        node->subscriber_list = RT_NULL;
        return RT_EOK;  // 成功返回
    }
    else
        return RT_ERROR;  // 已发布，返回错误
}

/**
  * @brief  订阅一个ORB主题
  * @param  *node: ORB节点指针
  * @param  *event: 事件指针，用于orb_check()检查更新
  * @retval RT_EOK表示成功，RT_ERROR表示失败
  * @note   此函数为订阅者创建一个事件对象，并添加到订阅者链表中
  */
rt_err_t orb_subscribe(orb_node *node, rt_uint32_t *event)
{
    rt_err_t err;          // 错误码
    rt_uint32_t level;     // 中断状态
    
    struct rt_event *update;             // 事件对象指针
    struct orb_subscriber *ptr;          // 遍历链表的指针
    struct orb_subscriber *new_subscriber; // 新订阅者指针
    char name[RT_NAME_MAX+4] = "orb_";   // 事件名称
    rt_thread_t self = rt_thread_self(); // 当前线程
    
    // 检查主题是否已发布
    if(node->orb_data == RT_NULL)
    {
        rt_thread_delay(10);  // 等待10个时钟滴答
        if(node->orb_data == RT_NULL) return RT_ERROR;  // 再次检查，仍为空则返回错误
    }
    
    level = rt_hw_interrupt_disable();  // 关中断，保护临界区
    node->subscriber_num++;  // 增加订阅者数量
    
    // 构建事件名称，使用当前线程名
    strcpy(&name[4], self->parent.name);
    
    // 分配并初始化事件对象
    update = (struct rt_event*)rt_malloc(sizeof(struct rt_event));
    err = rt_event_init(update, name, RT_IPC_FLAG_FIFO);
    if(err != RT_EOK)
    {
        rt_hw_interrupt_enable(level);  // 恢复中断
        return err;  // 初始化失败返回错误
    }
    
    *event = (rt_uint32_t)update;  // 将事件句柄通过参数返回
    
    // 创建新订阅者节点
    new_subscriber = (struct orb_subscriber*)rt_malloc(sizeof(struct orb_subscriber));
    new_subscriber->next = RT_NULL;                     // 设置下一个节点为空
    strcpy(new_subscriber->subscriber, self->parent.name);  // 复制订阅者名称
    new_subscriber->update = update;                    // 关联事件对象
    
    // 将新订阅者添加到链表尾部
    if(node->subscriber_list == RT_NULL)  // 链表为空
    {
        node->subscriber_list = new_subscriber;  // 设置为第一个节点
    }
    else  // 链表非空
    {
        ptr = node->subscriber_list;
        // 遍历到链表尾部
        while(ptr->next != RT_NULL)
        {
            ptr = ptr->next;
        }
        ptr->next = new_subscriber;  // 添加到尾部
    }
    
    rt_hw_interrupt_enable(level);  // 恢复中断
    return RT_EOK;  // 成功返回
}

/**
  * @brief  取消订阅一个ORB主题
  * @param  *node: ORB节点指针
  * @param  subscriber: 订阅者线程指针
  * @retval RT_EOK
  * @note   此函数当前未实现，直接返回成功
  */
rt_err_t orb_unsubscribe(orb_node *node, rt_thread_t subscriber)
{   
    return RT_EOK;  // 暂未实现，直接返回成功
}

/**
  * @brief  发布新数据到ORB主题
  * @param  *node: ORB节点指针
  * @param  *structure: 原始数据指针
  * @retval 最后一个订阅者的发布状态
  * @note   此函数将数据复制到主题数据区，并通知所有订阅者
  */
rt_err_t orb_publish(orb_node *node, void *structure)
{
    rt_err_t err = RT_EOK;           // 返回的错误码
    rt_err_t err_tmp;                // 临时错误码
    struct orb_subscriber *ptr;      // 遍历链表的指针
    rt_uint32_t level;               // 中断状态
    
    // 关中断，保护临界区
    level = rt_hw_interrupt_disable();
    // 将新数据复制到主题数据区
    rt_memcpy(node->orb_data, structure, node->size);
    rt_hw_interrupt_enable(level);  // 恢复中断
    
    // 遍历订阅者链表，发送事件通知
    ptr = node->subscriber_list;
    while(ptr != RT_NULL)
    {
        err_tmp = rt_event_send((ptr->update), EVENT_ORB_DATA_UPDATE);
        if(err_tmp != RT_EOK)
            err = err_tmp;  // 记录错误，但不中断循环
        ptr = ptr->next;  // 移动到下一个订阅者
    }
    return err;  // 返回最后一个订阅者的发送状态
}

/**
  * @brief  检查ORB主题是否有更新
  * @param  *update: 事件指针
  * @param  timeout: 等待超时时间
  * @retval RT_EOK表示有更新，RT_ERROR表示超时或错误
  * @note   此函数等待主题更新事件，可以设置超时时间
  */
rt_err_t orb_check(rt_uint32_t *update, rt_int32_t timeout)
{
    rt_uint32_t e;  // 接收的事件
    // 接收事件，如果事件发生则返回成功
    return rt_event_recv((struct rt_event*)*update, EVENT_ORB_DATA_UPDATE,
        RT_EVENT_FLAG_OR | RT_EVENT_FLAG_CLEAR,
        timeout, &e);
}

/**
  * @brief  复制ORB主题的最新数据
  * @param  *node: ORB节点指针
  * @param  *buffer: 目标缓冲区指针
  * @retval RT_EOK
  * @note   此函数从主题数据区复制数据到指定缓冲区
  */
rt_err_t orb_copy(orb_node *node, void *buffer)
{
    rt_uint32_t level;  // 中断状态
    
    // 关中断，保护临界区
    level = rt_hw_interrupt_disable();
    // 从主题数据区复制数据到缓冲区
    rt_memcpy(buffer, node->orb_data, node->size);
    rt_hw_interrupt_enable(level);  // 恢复中断
    
    return RT_EOK;  // 成功返回
}
