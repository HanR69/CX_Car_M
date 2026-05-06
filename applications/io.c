/* 串口通信协议处理模块
 * 本模块实现了自定义串口通信协议，包括数据包的封装、解析、发送和接收
 * 支持多线程安全的数据传输，通过互斥锁保护共享资源
 */

#include "io.h"  // IO模块头文件

// 定义并创建io_list_combined主题，用于发布IO数据
ORB_DEFINE(io_list_combined, io_list_combined_s);
io_list_combined_s io_list_data = {0};  // IO数据变量，初始化为零

// 全局变量定义
static rt_device_t serial_dev;          // 串口设备句柄
struct rt_semaphore rx_pack_sem;        // 接收完成信号量
static struct rt_mutex io_mutex;        // IO操作互斥锁，保护发送和接收的线程安全

// 数据包缓冲区
static uint8_t pack_buff[MAX_PACKAGE_SIZE];      // 接收数据包缓冲区
static uint8_t pack_usr_buff[MAX_PACKAGE_SIZE];  // 用户数据缓冲区
static uint8_t sync_ack = 0;                     // 同步确认标志
Package_Def Recv_Package;                        // 接收包结构体

// 定义最小值宏
#define min(a, b) ((a) > (b) ? (b) : (a))

/**
 * 串口接收中断回调函数
 * 参数：
 *   dev: 设备句柄
 *   size: 接收数据大小
 * 返回值：RT_EOK
 */
static rt_err_t serial_rx_ind(rt_device_t dev, rt_size_t size)
{	
	rt_sem_release(&rx_pack_sem);  // 释放接收信号量
    return RT_EOK;
}

/**
 * 发送数据到串口
 * 参数：
 *   buff: 要发送的数据缓冲区
 *   size: 数据大小
 * 返回值：成功返回RT_EOK，失败返回-RT_ERROR
 */
static rt_err_t send(uint8_t* buff, uint32_t size)
{
	rt_size_t bytes;
	
	// 调用RT-Thread设备驱动接口发送数据
	bytes = rt_device_write(serial_dev, 0, (const void *)buff, size);
	if(bytes != size)  // 发送字节数与预期不符
		return -RT_ERROR;
	
	return RT_EOK;
}

/**
 * CRC8校验和计算函数
 * 参数：
 *   buf: 数据缓冲区
 *   len: 数据长度
 * 返回值：CRC8校验和
 * 使用预设的crc8_table表进行计算
 */
uint16_t checksum_crc8(uint8_t *buf, uint16_t len)
{
    uint8_t check = 0;
    while (len--) {
        check = crc8_table[check ^ (*buf++)];
    }
    return ((uint16_t) check) & 0x00FF;
}

/**
 * 释放接收包内存
 * 参数：
 *   package: 要释放的包结构体
 */
void free_pack(Package_Def* package)
{
	if(package->len > 0 && package->usr_data != NULL){
		free(package->usr_data);  // 释放用户数据内存
	}
}

/**
 * 释放发送包内存
 * 参数：
 *   send_pack: 要释放的发送包结构体
 */
void free_sendpack(SendPackage_Def* send_pack)
{
	if(send_pack->send_buff != NULL){
		free(send_pack->send_buff);  // 释放发送缓冲区内存
	}
}

/**
 * 创建数据包
 * 参数：
 *   data: 用户数据
 *   cmd: 命令字
 *   len: 数据长度
 *   package: 输出的包结构体
 * 返回值：成功返回1，失败返回0
 */
uint8_t make_package(uint8_t* data, char cmd, uint16_t len, Package_Def* package)
{
	uint16_t i;
	
	// 设置包头
	package->head[0] = 0xAA;
	package->head[1] = 0x55;
	
	// 设置命令和长度
	package->cmd = cmd;
	package->len = len;

    // 拷贝用户数据
	if(len > 0){
		// 为用户数据分配内存
		package->usr_data = malloc(len);
		if(package->usr_data == NULL){
			rt_kprintf("Make_Package Heap is not enough:%d\n", len);
			return 0;  // 内存分配失败
		}
	}
	// 复制数据
	for(i = 0; i < len; i++){
		package->usr_data[i] = data[i];	
	}
	
	return 1;  // 创建成功
}

/**
 * 将包结构体转换为发送包
 * 参数：
 *   package: 输入的包结构体
 *   send_pack: 输出的发送包结构体
 * 返回值：成功返回1，失败返回0
 */
uint8_t package2sendpack(const Package_Def package, SendPackage_Def* send_pack)
{
	int i;
	// 计算发送缓冲区大小（包大小+额外头部信息）
	send_pack->buff_size = package.len + PACK_SIZE_EXCEPT_DATA;
	// 为发送缓冲区分配内存
	send_pack->send_buff = malloc(send_pack->buff_size);
	if(send_pack->send_buff == NULL){
		rt_kprintf("Package2SendPack Heap is not enough:%d\n", send_pack->buff_size);
		return 0;  // 内存分配失败
	}
	
	// 填充包头
	send_pack->send_buff[0] = package.head[0];
	send_pack->send_buff[1] = package.head[1];
	send_pack->send_buff[2] = package.cmd;
	send_pack->send_buff[3] = package.len;
	
	// 复制用户数据
	for(i = 0; i < package.len; i++){
		send_pack->send_buff[4+i] = package.usr_data[i];
	}
	// 计算并添加CRC校验和
	send_pack->send_buff[4+package.len] = checksum_crc8((uint8_t*)&send_pack->send_buff[2], send_pack->send_buff[3] + 2);
	
	return 1;  // 转换成功
}

/**
 * 解析接收到的数据包
 * 参数：
 *   data: 原始数据
 *   package: 输出的包结构体
 * 返回值：错误代码，0表示成功
 *   0x01: 数据为空
 *   0x02: 包头非法
 *   0x04: CRC校验失败
 */
uint8_t parse_package(const uint8_t* data, Package_Def* package)
{
	static Package_Def tempPack;  // 临时包结构体
	uint8_t correct_checksum;     // 正确的校验和
	int i;
	
	if(data == NULL){
		rt_kprintf("ParsePackage data NULL\n");
		return 0x01;  // 数据为空错误
	}
	
	// 解析包头、命令和长度
	tempPack.head[0] = data[0];
	tempPack.head[1] = data[1];
	tempPack.cmd = data[2];
	tempPack.len = data[3];
	
	// 检查包头
	if(tempPack.head[0] != 0xAA || tempPack.head[1] != 0x55){
		rt_kprintf("ParsePackage pack head illegal\n");
		return 0x02;  // 包头非法错误
	}

	// 如果有用户数据，复制到缓冲区
	if(tempPack.len > 0){
		tempPack.usr_data = pack_usr_buff;  // 使用静态缓冲区
		
		for(i = 0; i < min(sizeof(pack_usr_buff), tempPack.len); i++){
			tempPack.usr_data[i] = (uint8_t)data[4+i];
		}
	}

	// 获取CRC校验和
	tempPack.crc = data[4+tempPack.len];

	// 计算正确的校验和
	correct_checksum = checksum_crc8((uint8_t*)&tempPack.cmd, tempPack.len + 2);
	if(tempPack.crc != correct_checksum){
		return 0x04;  // CRC校验失败
	}
	
	// 将临时包数据复制到输出包
	if(tempPack.len > 0){
		package->usr_data = tempPack.usr_data;
	}

	package->head[0] = tempPack.head[0];
	package->head[1] = tempPack.head[1];
	package->cmd = tempPack.cmd;
	package->len = tempPack.len;
	package->crc = tempPack.crc;
	
	return 0;  // 解析成功
}

/**
 * 等待完整数据包的状态机
 * 参数：
 *   c: 当前接收的字节
 *   pack_buff: 数据包缓冲区
 * 返回值：1表示收到完整包，0表示包不完整
 */
uint8_t wait_complete_pack(uint8_t c, uint8_t* pack_buff)
{
	// 状态定义
	#define WAIT_HEAD_1	0x00  // 等待第一个包头字节
	#define WAIT_HEAD_2	0x01  // 等待第二个包头字节
	#define WAIT_CMD	0x02  // 等待命令字
	#define WAIT_LEN	0x03  // 等待长度字节
	#define WAIT_DATA	0x04  // 等待数据字节
	#define WAIT_CS		0x05  // 等待校验和字节
	
	uint8_t res = 0;             // 返回值
	static uint8_t status = WAIT_HEAD_1;  // 当前状态
	static uint16_t data_cnt = 0;         // 数据计数器
	
	switch(status)
	{
		case WAIT_HEAD_1:  // 等待第一个包头字节0xAA
		{
			if(c == 0xAA){
				pack_buff[0] = c;  // 保存字节
				status = WAIT_HEAD_2;  // 切换到下一个状态
			}
			
			res = 0;  // 包不完整
		} break;
		
		case WAIT_HEAD_2:  // 等待第二个包头字节0x55
		{
			if(c == 0x55)
			{
				pack_buff[1] = c;
				status = WAIT_CMD;  // 切换到命令字状态
			}
			else if(c != 0xAA)  // 如果不是0x55也不是0xAA，重新开始
			{
				status = WAIT_HEAD_1;
			}
			
			res = 0;  // 包不完整
		} break;
		
		case WAIT_CMD:  // 等待命令字
		{
			pack_buff[2] = c;	
			status = WAIT_LEN;  // 切换到长度状态
			
			res = 0;  // 包不完整
		} break;
		
		case WAIT_LEN:  // 等待长度字节
		{
			pack_buff[3] = c;	
			if(*(uint8_t*)&pack_buff[3] > (MAX_PACKAGE_SIZE-PACK_SIZE_EXCEPT_DATA)){
				status = WAIT_DATA;  // 有数据，切换到数据状态
			}else{
				status = WAIT_CS;  // 无数据，切换到校验和状态
			}
			data_cnt = 0;  // 重置数据计数器
			
			res = 0;  // 包不完整
		} break;
		
		case WAIT_DATA:  // 等待数据字节
		{
			pack_buff[4+data_cnt] = c;
			data_cnt++;		
			if(data_cnt >= *(uint8_t*)&pack_buff[3]){  // 数据接收完成
				status = WAIT_CS;  // 切换到校验和状态
			}
			res = 0;  // 包不完整
		} break;
		
		case WAIT_CS:  // 等待校验和字节
		{
			pack_buff[4+data_cnt] = c;
			// 检查校验和
			if(c == checksum_crc8((uint8_t*)&pack_buff[2], pack_buff[3]+2))
			{
				status = WAIT_HEAD_1;	// 校验和正确，重置状态
				res = 1;	// 返回完整包
			}
			else
			{
				status = WAIT_HEAD_1;	// 校验和错误，重置状态
				res = 0;  // 包错误
			}
		} break;
	}
	
	return res;  // 返回状态
}

/**
 * 发送数据包
 * 参数：
 *   cmd: 命令字
 *   data: 用户数据
 *   len: 数据长度
 * 返回值：成功返回1，失败返回0
 */
uint8_t send_package(uint8_t cmd, uint8_t* data, uint16_t len)
{
	Package_Def pack;            // 包结构体
	SendPackage_Def send_pack;   // 发送包结构体
	
	// 获取互斥锁，确保线程安全
	rt_mutex_take(&io_mutex, RT_WAITING_FOREVER);
	
	// 创建包
	if(!make_package(data, cmd, len, &pack)){
		rt_mutex_release(&io_mutex);
		return 0;  // 创建失败
	}
	
	// 转换为发送包
	package2sendpack(pack, &send_pack);
	
	// 发送数据
	send(send_pack.send_buff, send_pack.buff_size);
	
	// 释放互斥锁
	rt_mutex_release(&io_mutex);
	
	// 释放内存
	free_pack(&pack);
	free_sendpack(&send_pack);
	
	return 1;  // 发送成功
}

/**
 * 检查同步是否完成
 * 返回值：同步确认标志
 */
uint8_t sync_finish(void)
{
	return sync_ack;
}

/**
 * 处理接收到的数据包
 * 根据命令字执行相应操作
 * 参数：
 *   package: 接收到的包结构体
 */
void handle_package(const Package_Def package)
{
	switch(package.cmd){
		case CMD_REBOOT:  // 重启命令
		{
			NVIC_SystemReset();  // 系统复位
		} break;
		
		case PACKET_FUNC_DIFF:  // 差分数据命令
		{
			 // 解析差分数据并发布到ORB主题
			 io_list_data.differential_data = *((differential_combined_s*)package.usr_data);
			 orb_publish(ORB_ID(io_list_combined), &io_list_data);
		} break;
		
		default:  // 未知命令
		break;
	}
}

/**
 * 处理输入的单个字节
 * 参数：
 *   ch: 输入的字节
 */
void protocol_input_byte(uint8_t ch)
{
	uint8_t ret;
	// 等待完整包
	if(wait_complete_pack(ch, pack_buff))
	{
		// 解析包
		ret = parse_package(pack_buff, &Recv_Package);
		
		if(ret){  // 解析失败
			// 错误处理（可在此添加错误处理代码）
		}else{	// 解析成功			
			handle_package(Recv_Package);  // 处理包
		}	
	}
}

/**
 * IO发送数据线程函数
 * 参数：
 *   parameter: 线程参数
 */
void io_send_data(void *parameter)
{
	uint32_t now, time_imu, time_led;
	time_led = time_nowMs();  // 记录当前时间

	while(1)
	{
		rt_thread_mdelay(5);	// 延时5毫秒
		// 注意：此函数目前为空，可以在此添加周期性发送数据的代码
	}
}

/**
 * IO主线程函数
 * 初始化串口设备，创建接收线程，处理接收数据
 * 参数：
 *   parameter: 线程参数
 */
void io_main(void *parameter)
{
	struct serial_configure io_config = RT_SERIAL_CONFIG_DEFAULT;
	
	// 发布IO数据主题
	orb_advertise(ORB_ID(io_list_combined), &io_list_data);
	
	// 查找串口设备
	serial_dev = rt_device_find("uart4");
	if(serial_dev == RT_NULL)
	{
		rt_kprintf("serial device %s not found!\r\n", "uart4");
	}
	
	// 初始化接收信号量
	rt_sem_init(&rx_pack_sem, "rx4", 0, 0);
	
	// 设置接收回调
	rt_device_set_rx_indicate(serial_dev, serial_rx_ind);
	
	// 打开串口设备，使用DMA接收
	rt_device_open(serial_dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_DMA_RX);
	
	// 配置串口参数
	io_config.baud_rate = BAUD_RATE_921600;  // 波特率921600
	if (RT_EOK != rt_device_control(serial_dev, RT_DEVICE_CTRL_CONFIG, (void *)&io_config))
	{
		rt_kprintf("uart4 config baud rate failed.\n");
	}
	
	// 初始化互斥锁
	rt_mutex_init(&io_mutex, "io_mutex", RT_IPC_FLAG_FIFO);
	
	// 创建发送数据线程
	rt_thread_t tid = rt_thread_create("io_send", io_send_data, RT_NULL, 1024, 11, 1);
	if (tid != RT_NULL)
	{
		rt_thread_startup(tid);  // 启动线程
	}
	
	// 主循环
	while(1)
	{
		// 等待接收信号量，超时20ms
		if (rt_sem_take(&rx_pack_sem, 20) == RT_EOK)
		{
			uint8_t ch;									
			// 读取所有可用数据
			while(rt_device_read(serial_dev, 0, &ch, 1))
			{							
				protocol_input_byte(ch);  // 处理每个字节
			}	
		}
	}
}
