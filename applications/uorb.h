#ifndef _UORB_H_  // 防止头文件被重复包含
#define _UORB_H_

#include "rtthread.h"  // RT-Thread操作系统头文件
#include "stdint.h"    // 标准整数类型头文件

/* ORB事件定义 */
#define EVENT_ORB_DATA_UPDATE   0x02  // 数据更新事件标志

/* ORB主题ID宏定义 */
#define ORB_ID(_name)		&__orb_##_name  // 获取主题节点指针

/* ORB声明宏定义 */
#define ORB_DECLARE(_name) extern orb_node __orb_##_name  // 声明外部ORB节点

/* 订阅者结构体定义 */
typedef struct orb_subscriber
{
    void *update;                       // 事件句柄，用于数据更新通知
    char subscriber[RT_NAME_MAX];       // 订阅者名称
    struct orb_subscriber *next;        // 指向下一个订阅者的指针
} orb_subscriber;	

/* ORB节点结构体定义 */
typedef struct orb_node 
{
    char *name;                     // 主题名称
    uint32_t size;                  // 主题数据大小
    uint32_t updated_num;           // 更新计数
    uint32_t subscriber_num;        // 订阅者数量
    rt_thread_t advertiser;         // 发布者线程
    void *orb_data;                 // 主题数据指针
    orb_subscriber *subscriber_list; // 订阅者链表
} orb_node;
	
/**
 * 定义（实例化）uORB主题的元数据
 *
 * uORB元数据用于帮助确保更新和复制操作访问正确的数据
 *
 * 注意：每个主题只能有一个此宏的实例
 *
 * @param _name		主题名称
 * @param _struct	主题提供的数据结构
 */
#define ORB_DEFINE(_name, _struct)			\
        orb_node __orb_##_name = {	                \
		#_name,					            /* 主题名称 */ \
		sizeof(_struct),			        /* 数据结构大小 */ \
		0,                                  /* 更新计数初始化为0 */ \
		0,                                  /* 订阅者数量初始化为0 */ \
		RT_NULL,	                        /* 发布者初始化为空 */ \
		RT_NULL,                           /* 主题数据指针初始化为空 */ \
		RT_NULL                            /* 订阅者链表初始化为空 */ \
	};

/* 函数声明 */

/**
  * @brief  发布一个ORB主题
  * @param  *node: ORB节点指针
  * @param  *structure: 原始数据指针
  * @retval 操作状态，RT_EOK表示成功，-RT_ERROR表示错误
  */
rt_err_t orb_advertise(orb_node *node, void *structure);
	
/**
  * @brief  订阅一个ORB主题
  * @param  *node: ORB节点指针
  * @param  *event: 事件指针，用于orb_check()检查更新
  * @retval 操作状态，RT_EOK表示成功，-RT_ERROR表示错误
  */
rt_err_t orb_subscribe(orb_node *node, rt_uint32_t *event);

	
/**
  * @brief  发布新数据到ORB主题
  * @param  *node: ORB节点指针
  * @param  *structure: 原始数据指针
  * @retval 操作状态，RT_EOK表示成功，-RT_ERROR表示错误
  */
rt_err_t orb_publish(orb_node *node, void *structure);

/**
  * @brief  检查ORB主题是否有更新
  * @param  *update: 事件指针
  * @param  timeout: 等待超时时间
  * @retval 操作状态，RT_EOK表示有更新，-RT_ERROR表示超时或错误
  */
rt_err_t orb_check(rt_uint32_t *update, rt_int32_t timeout);

/**
  * @brief  复制ORB主题的最新数据
  * @param  *node: ORB节点指针
  * @param  *buffer: 目标缓冲区指针
  * @retval 操作状态，RT_EOK表示成功
  */
rt_err_t orb_copy(orb_node *node, void *buffer);

#endif

