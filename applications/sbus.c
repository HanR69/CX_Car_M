/* SBUS遥控器接收模块
 * 本模块实现了SBUS协议的解析和处理
 * SBUS是一种用于航模遥控器的串行通信协议，支持最多18个通道
 */

#include "sbus.h"  // SBUS模块头文件

// 定义并创建rc_combined主题，用于发布遥控器通道数据
ORB_DEFINE(rc_combined, rc_combined_s);
rc_combined_s rc_data = {0};  // 遥控器数据变量，初始化为零

// 全局变量定义
static rt_device_t sbus_dev;              // SBUS串口设备句柄
struct rt_semaphore sbus_rx_pack_sem;     // 接收完成信号量
static RING_BUFFER_Def sbus_rb;          // 环形缓冲区，用于存储接收到的SBUS数据

// 通道定义
#define STARRYIO_RC_INPUT_CHANNELS	18  // 系统支持的最大通道数

// SBUS协议定义
#define SBUS_START_SYMBOL	0x0f         // SBUS帧起始字节
#define SBUS_INPUT_CHANNELS	16           // SBUS标准通道数
#define SBUS_FLAGS_BYTE		23           // 标志字节在帧中的位置
#define SBUS_FAILSAFE_BIT	3            // 失控保护位在标志字节中的位置
#define SBUS_FRAMELOST_BIT	2            // 帧丢失位在标志字节中的位置

// 默认更新频率
#define SBUS_DEFAULT_RATE_HZ	72

/*
  Futaba FX-30/R6108SB遥控器实测值：
    -+100% TX: PCM 1.100/1.520/1.950ms -> SBUS原始值: 350/1024/1700 (100% ATV)
    -+140% TX: PCM 0.930/1.520/2.112ms -> SBUS原始值: 78/1024/1964 (140% ATV)
    -+152% TX: PCM 0.884/1.520/2.160ms -> SBUS原始值: 1/1024/2047 (140% ATV加上额外调整)
*/

// SBUS原始值范围定义
#define SBUS_RANGE_MIN 200.0f     // SBUS原始最小值
#define SBUS_RANGE_MAX 1800.0f    // SBUS原始最大值

// 目标PPM值范围定义
#define SBUS_TARGET_MIN 1000.0f   // 目标PPM最小值
#define SBUS_TARGET_MAX 2000.0f   // 目标PPM最大值

// 计算缩放因子和偏移量
#define SBUS_SCALE_FACTOR ((SBUS_TARGET_MAX - SBUS_TARGET_MIN) / (SBUS_RANGE_MAX - SBUS_RANGE_MIN))
#define SBUS_SCALE_OFFSET (int)(SBUS_TARGET_MIN - (SBUS_SCALE_FACTOR * SBUS_RANGE_MIN + 0.5f))

// SBUS2帧大小定义
#define SBUS_FRAME_SIZE_RX_VOLTAGE	3  // 接收机电压帧大小
#define SBUS_FRAME_SIZE_GPS_DIGIT	3  // GPS数字帧大小

// SBUS解码状态枚举
static enum SBUS_DECODE_STATE {
	SBUS_DECODE_STATE_DESYNC = 0xFFF,          // 同步丢失状态
	SBUS_DECODE_STATE_SBUS_START = 0x2FF,      // SBUS起始状态
	SBUS_DECODE_STATE_SBUS1_SYNC = 0x00,       // SBUS1同步状态
	SBUS_DECODE_STATE_SBUS2_SYNC = 0x1FF,      // SBUS2同步状态
	SBUS_DECODE_STATE_SBUS2_RX_VOLTAGE = 0x04, // SBUS2接收机电压状态
	SBUS_DECODE_STATE_SBUS2_GPS = 0x14,        // SBUS2 GPS状态
	SBUS_DECODE_STATE_SBUS2_DATA1 = 0x24,      // SBUS2数据1状态
	SBUS_DECODE_STATE_SBUS2_DATA2 = 0x34       // SBUS2数据2状态
} sbus_decode_state = SBUS_DECODE_STATE_DESYNC;  // 初始状态为同步丢失

// 帧大小定义
#define SBUS_FRAME_SIZE			25  // SBUS帧大小
#define SBUS_BUFFER_SIZE		(SBUS_FRAME_SIZE + SBUS_FRAME_SIZE / 2)  // 缓冲区大小

// 帧缓冲区
static uint8_t	sbus_frame[SBUS_FRAME_SIZE + (SBUS_FRAME_SIZE / 2)];

// 部分帧计数器
static unsigned partial_frame_count;
// SBUS1帧延迟（微秒）
static unsigned sbus1_frame_delay = (1000U * 1000U) / SBUS_DEFAULT_RATE_HZ;

// 时间记录
static uint64_t last_rx_time;     // 最后接收时间
static uint64_t last_frame_time;  // 最后完整帧时间
static uint64_t last_txframe_time = 0;  // 最后发送帧时间

// 丢帧计数器
static unsigned sbus_frame_drops;

// 函数声明
uint16_t sbus_read(uint8_t* buf, uint16_t size);

/**
 * 获取丢帧数量
 * 返回值：丢帧计数
 */
unsigned sbus_dropped_frames(void)
{
	return sbus_frame_drops;
}

/*
 * SBUS解码矩阵
 *
 * 每个通道值可以来自最多3个输入字节。矩阵中的每一行描述了最多三个字节，
 * 每个条目包含：
 *
 * - 字节在数据部分中的偏移
 * - 应用于数据字节的右移位数
 * - 数据字节的掩码
 * - 应用于结果的左移位数，以构成通道值
 */
struct sbus_bit_pick {
	uint8_t byte;    // 字节偏移
	uint8_t rshift;  // 右移位数
	uint8_t mask;    // 掩码
	uint8_t lshift;  // 左移位数
};

// SBUS解码矩阵，定义了16个通道如何从25字节帧中提取
static const struct sbus_bit_pick sbus_decoder[SBUS_INPUT_CHANNELS][3] = {
	/* 通道0 */ { { 0, 0, 0xff, 0}, { 1, 0, 0x07, 8}, { 0, 0, 0x00,  0} },
	/* 通道1 */ { { 1, 3, 0x1f, 0}, { 2, 0, 0x3f, 5}, { 0, 0, 0x00,  0} },
	/* 通道2 */ { { 2, 6, 0x03, 0}, { 3, 0, 0xff, 2}, { 4, 0, 0x01, 10} },
	/* 通道3 */ { { 4, 1, 0x7f, 0}, { 5, 0, 0x0f, 7}, { 0, 0, 0x00,  0} },
	/* 通道4 */ { { 5, 4, 0x0f, 0}, { 6, 0, 0x7f, 4}, { 0, 0, 0x00,  0} },
	/* 通道5 */ { { 6, 7, 0x01, 0}, { 7, 0, 0xff, 1}, { 8, 0, 0x03,  9} },
	/* 通道6 */ { { 8, 2, 0x3f, 0}, { 9, 0, 0x1f, 6}, { 0, 0, 0x00,  0} },
	/* 通道7 */ { { 9, 5, 0x07, 0}, {10, 0, 0xff, 3}, { 0, 0, 0x00,  0} },
	/* 通道8 */ { {11, 0, 0xff, 0}, {12, 0, 0x07, 8}, { 0, 0, 0x00,  0} },
	/* 通道9 */ { {12, 3, 0x1f, 0}, {13, 0, 0x3f, 5}, { 0, 0, 0x00,  0} },
	/* 通道10 */ { {13, 6, 0x03, 0}, {14, 0, 0xff, 2}, {15, 0, 0x01, 10} },
	/* 通道11 */ { {15, 1, 0x7f, 0}, {16, 0, 0x0f, 7}, { 0, 0, 0x00,  0} },
	/* 通道12 */ { {16, 4, 0x0f, 0}, {17, 0, 0x7f, 4}, { 0, 0, 0x00,  0} },
	/* 通道13 */ { {17, 7, 0x01, 0}, {18, 0, 0xff, 1}, {19, 0, 0x03,  9} },
	/* 通道14 */ { {19, 2, 0x3f, 0}, {20, 0, 0x1f, 6}, { 0, 0, 0x00,  0} },
	/* 通道15 */ { {20, 5, 0x07, 0}, {21, 0, 0xff, 3}, { 0, 0, 0x00,  0} }
};

/**
 * SBUS帧解码函数
 * 参数：
 *   frame_time: 帧时间戳
 *   frame: 原始SBUS帧数据
 *   values: 输出通道值数组
 *   num_values: 输出通道数量
 *   sbus_failsafe: 输出失控保护标志
 *   sbus_frame_drop: 输出帧丢失标志
 *   max_values: 最大通道数
 * 返回值：成功解码返回true，否则返回false
 */
bool sbus_decode(uint64_t frame_time, uint8_t *frame, uint16_t *values, uint16_t *num_values,
	    bool *sbus_failsafe, bool *sbus_frame_drop, uint16_t max_values)
{
	// 检查帧起始标志，避免不同步情况
	if ((frame[0] != SBUS_START_SYMBOL)) {
		sbus_frame_drops++;  // 增加丢帧计数
#ifdef SBUS_DEBUG
		// 调试模式下打印帧数据
		rt_kprintf("DECODE FAIL: ");
		for (unsigned i = 0; i < SBUS_FRAME_SIZE; i++) {
			rt_kprintf("%0x ", frame[i]);
		}
		rt_kprintf("\n");
#endif
		sbus_decode_state = SBUS_DECODE_STATE_DESYNC;  // 状态设为同步丢失
		return false;
	}

	// 检查帧类型（通过最后一个字节）
	switch (frame[24]) {
	case 0x00:
		// SBUS1类型
		sbus_decode_state = SBUS_DECODE_STATE_SBUS1_SYNC;
		break;
	case 0x04:
		// 接收机电压帧
		sbus_decode_state = SBUS_DECODE_STATE_SBUS2_RX_VOLTAGE;
		break;
	case 0x14:
		// GPS/气压计帧
		sbus_decode_state = SBUS_DECODE_STATE_SBUS2_GPS;
		break;
	case 0x24:
		// 未知SBUS2数据
		sbus_decode_state = SBUS_DECODE_STATE_SBUS2_SYNC;
		break;
	case 0x34:
		// 未知SBUS2数据
		sbus_decode_state = SBUS_DECODE_STATE_SBUS2_SYNC;
		break;
	default:
		// 无效帧类型
#ifdef SBUS_DEBUG
		rt_kprintf("DECODE FAIL: END MARKER\n");
#endif
		sbus_decode_state = SBUS_DECODE_STATE_DESYNC;
		return false;
	}

	// 记录最后完整帧时间
	last_frame_time = frame_time;

	// 计算要解码的通道数
	unsigned chancount = (max_values > SBUS_INPUT_CHANNELS) ?
			     SBUS_INPUT_CHANNELS : max_values;

	// 使用解码矩阵提取通道数据
	for (unsigned channel = 0; channel < chancount; channel++) {
		unsigned value = 0;

		// 每个通道最多从3个字节提取数据
		for (unsigned pick = 0; pick < 3; pick++) {
			const struct sbus_bit_pick *decode = &sbus_decoder[channel][pick];

			if (decode->mask != 0) {
				// 提取数据片段
				unsigned piece = frame[1 + decode->byte];
				piece >>= decode->rshift;
				piece &= decode->mask;
				piece <<= decode->lshift;

				value |= piece;  // 合并到通道值
			}
		}

		// 将0-2048的原始值转换为1000-2000的PPM值
		values[channel] = (uint16_t)(value * SBUS_SCALE_FACTOR + .5f) + SBUS_SCALE_OFFSET;
	}

	// 如果支持更多通道，解码开关通道
	if (max_values > 17 && chancount > 15) {
		chancount = 18;

		// 通道17（索引16）
		values[16] = (frame[SBUS_FLAGS_BYTE] & (1 << 0)) * 1000 + 998;
		// 通道18（索引17）
		values[17] = (frame[SBUS_FLAGS_BYTE] & (1 << 1)) * 1000 + 998;
	}

	// 记录解码的通道数
	*num_values = chancount;

	// 解码失控保护和帧丢失标志
	if (frame[SBUS_FLAGS_BYTE] & (1 << SBUS_FAILSAFE_BIT)) {
		// 失控保护激活
		*sbus_failsafe = true;
		*sbus_frame_drop = true;
	} else if (frame[SBUS_FLAGS_BYTE] & (1 << SBUS_FRAMELOST_BIT)) {
		// 帧丢失（注意：这只是丢帧，不是完全失控）
		*sbus_failsafe = false;
		*sbus_frame_drop = true;
	} else {
		// 正常状态
		*sbus_failsafe = false;
		*sbus_frame_drop = false;
	}

	return true;
}

/**
 * SBUS数据解析函数
 * 参数：
 *   now: 当前时间
 *   frame: 原始数据帧
 *   len: 数据长度
 *   values: 输出通道值数组
 *   num_values: 输出通道数量
 *   sbus_failsafe: 输出失控保护标志
 *   sbus_frame_drop: 输出帧丢失标志
 *   frame_drops: 输出总丢帧数
 *   max_channels: 最大通道数
 * 返回值：成功解析返回true，否则返回false
 */
bool sbus_parse(uint64_t now, uint8_t *frame, unsigned len, uint16_t *values, 
	uint16_t *num_values, bool *sbus_failsafe, bool *sbus_frame_drop, unsigned *frame_drops, uint16_t max_channels)
{
	unsigned i;
	last_rx_time = now;  // 更新最后接收时间

	bool decode_ret = false;  // 解码返回值

	// 遍历所有接收到的字节
	for (i = 0; i < len; i++) {
		// 溢出检查
		if (partial_frame_count == sizeof(sbus_frame) / sizeof(sbus_frame[0])) {
			partial_frame_count = 0;
			sbus_decode_state = SBUS_DECODE_STATE_DESYNC;
#ifdef SBUS_DEBUG
			rt_kprintf("SBUS2: RESET (BUF LIM)\n");
#endif
		}

		if (partial_frame_count == SBUS_FRAME_SIZE) {
			partial_frame_count = 0;
			sbus_decode_state = SBUS_DECODE_STATE_DESYNC;
#ifdef SBUS_DEBUG
			rt_kprintf("SBUS2: RESET (PACKET LIM)\n");
#endif
		}

		// 根据当前状态处理字节
		switch (sbus_decode_state) {
		case SBUS_DECODE_STATE_DESYNC:
			// 同步丢失状态，只寻找起始字节
			if (frame[i] == SBUS_START_SYMBOL) {
				sbus_decode_state = SBUS_DECODE_STATE_SBUS_START;
				partial_frame_count = 0;
				sbus_frame[partial_frame_count++] = frame[i];
			}
			break;
			
		case SBUS_DECODE_STATE_SBUS_START:
		case SBUS_DECODE_STATE_SBUS1_SYNC:
		case SBUS_DECODE_STATE_SBUS2_SYNC: {
				sbus_frame[partial_frame_count++] = frame[i];

				// 等待完整帧
				if (partial_frame_count < SBUS_FRAME_SIZE) {
					break;
				}

				// 尝试解码完整帧
				decode_ret = sbus_decode(now, sbus_frame, values, num_values, sbus_failsafe, sbus_frame_drop, max_channels);

				// 解码失败恢复：在包中查找第二个起始标志
				unsigned start_index = 0;
				if (!decode_ret && sbus_decode_state == SBUS_DECODE_STATE_DESYNC) {
					for (unsigned i = 1; i < partial_frame_count; i++) {
						if (sbus_frame[i] == SBUS_START_SYMBOL) {
							start_index = i;
							break;
						}
					}

					// 找到第二个起始标志
					if (start_index != 0) {
						// 移动缓冲区中的数据
						for (unsigned i = 0; i < partial_frame_count - start_index; i++) {
							sbus_frame[i] = sbus_frame[i + start_index];
						}

						partial_frame_count -= start_index;
						sbus_decode_state = SBUS_DECODE_STATE_SBUS_START;

#ifdef SBUS_DEBUG
						rt_kprintf("DECODE RECOVERY: %d\n", start_index);
#endif
					}
				}

				// 如果没有成功恢复，重置计数器
				if (start_index == 0) {
					partial_frame_count = 0;
				}
			}
			break;
			
		case SBUS_DECODE_STATE_SBUS2_RX_VOLTAGE: {
				sbus_frame[partial_frame_count++] = frame[i];

				if (partial_frame_count == 1 && sbus_frame[0] == SBUS_START_SYMBOL) {
					// 这个时隙未被使用，实际上是SBUS2同步
					sbus_decode_state = SBUS_DECODE_STATE_SBUS2_SYNC;
				}

				if (partial_frame_count < SBUS_FRAME_SIZE_RX_VOLTAGE) {
					break;
				}

				// 检查负载类型
				switch (sbus_frame[0]) {
				case 0x03: {
						// 接收机电压数据
						// 观测值示例：
						// (frame[0] == 0x3 && frame[1] == 0x84 && frame[2] == 0x0)
						// (frame[0] == 0x3 && frame[1] == 0xc4 && frame[2] == 0x0)
						// (frame[0] == 0x3 && frame[1] == 0x80 && frame[2] == 0x2f)
						// (frame[0] == 0x3 && frame[1] == 0xc0 && frame[2] == 0x2f)
#ifdef SBUS_DEBUG
						//uint16_t rx_voltage = (sbus_frame[1] << 8) | sbus_frame[2];
						//printf("rx_voltage %d\n", (int)rx_voltage);
#endif
					}
					partial_frame_count = 0;
					break;

				default:
					// 意外数据，回到同步状态
					sbus_decode_state = SBUS_DECODE_STATE_DESYNC;
					sbus_frame_drops++;
				}
			}
			break;

		case SBUS_DECODE_STATE_SBUS2_GPS: {
				sbus_frame[partial_frame_count++] = frame[i];

				if (partial_frame_count == 1 && sbus_frame[0] == SBUS_START_SYMBOL) {
					// 这个时隙未被使用，实际上是SBUS2同步
					sbus_decode_state = SBUS_DECODE_STATE_SBUS2_SYNC;
				}

				if (partial_frame_count < 24) {
					break;
				}

				// 检查负载类型
				switch (sbus_frame[0]) {
				case 0x13: {
						// GPS数据
#ifdef SBUS_DEBUG
						uint16_t gps_something = (frame[1] << 8) | frame[2];
						rt_kprintf("gps_something %d\n", (int)gps_something);
#endif
					}
					partial_frame_count = 0;
					break;

				default:
					// 意外数据，回到同步状态
					sbus_decode_state = SBUS_DECODE_STATE_DESYNC;
					sbus_frame_drops++;
				}
			}
			break;
			
		default:
#ifdef SBUS_DEBUG
			rt_kprintf("UNKNOWN PROTO STATE");
#endif
			decode_ret = false;
		}
	}

	// 返回丢帧计数
	if (frame_drops) {
		*frame_drops = sbus_frame_drops;
	}

	return decode_ret;
}

/**
 * 发送SBUS值到ORB主题
 * 返回值：0表示成功，1表示失败
 */
uint8_t send_sbus_value(void)
{
	int ret = 0;
	int i = 0;
	uint16_t rc_count = 0;
	uint16_t rc_values[STARRYIO_RC_INPUT_CHANNELS];
	bool sbus_failsafe, sbus_frame_drop;
	
	// 获取SBUS输入
	bool sbus_updated = sbus_input(rc_values, &rc_count, &sbus_failsafe, &sbus_frame_drop,
					STARRYIO_RC_INPUT_CHANNELS);
					
	// 如果SBUS数据已更新且没有失控保护和帧丢失
	if (sbus_updated && !sbus_failsafe && !sbus_frame_drop) {
		// 复制通道值
		for (i = 0; i < sys_param.rc_channel; i++) {
			rc_data.ch[i] = rc_values[i];
		}
		ret = 0;
		// 发布遥控器数据
		orb_publish(ORB_ID(rc_combined), &rc_data);
	} else {
		ret = 1;
	}

	return ret;
}

/**
 * SBUS输入处理函数
 * 参数：
 *   values: 输出通道值数组
 *   num_values: 输出通道数量
 *   sbus_failsafe: 输出失控保护标志
 *   sbus_frame_drop: 输出帧丢失标志
 *   max_channels: 最大通道数
 * 返回值：成功更新返回true，否则返回false
 */
bool sbus_input(uint16_t *values, uint16_t *num_values, bool *sbus_failsafe, 
		bool *sbus_frame_drop, uint16_t max_channels)
{
	int		ret = 1;
	uint64_t	now;

	/*
	 * SBUS协议不提供可靠的帧边界，
	 * 因此我们通过帧间延迟检测帧边界。
	 *
	 * 最小帧间隔为7ms；在100000bps下传输25字节需要约2ms。
	 *
	 * 我们期望只在字节到达时被调用，
	 * 如果调用间隔超过3ms，
	 * 我们读取的第一个字节将是帧的第一个字节。
	 *
	 * 在帧中字节丢失的情况下，这也提供了一定程度的保护。
	 * 当然，如果我们不丢失字节会更好...
	 */
	now = time_nowUs();

	// 读取字节，但不超过完成一个完整帧所需的数量
	uint8_t buf[SBUS_FRAME_SIZE * 2];
	bool sbus_decoded = false;

	ret = sbus_read(&buf[0], SBUS_FRAME_SIZE);

	// 如果读取失败，直接返回
	if (ret < 1) {
		return false;
	}

	// 尝试解码接收到的数据
	if (sbus_parse(now, &buf[0], ret, values, num_values, sbus_failsafe,
		       sbus_frame_drop, &sbus_frame_drops, max_channels)) {
		sbus_decoded = true;
	}

	return sbus_decoded;
}

/**
 * 从环形缓冲区读取数据
 * 参数：
 *   buf: 输出缓冲区
 *   size: 要读取的最大字节数
 * 返回值：实际读取的字节数
 */
uint16_t sbus_read(uint8_t* buf, uint16_t size)
{
	int cnt = 0;
	// 从环形缓冲区读取数据
	while ((sbus_rb.head != sbus_rb.tail) && (size--)) {
		buf[cnt++] = sbus_rb.buff[sbus_rb.tail];
		sbus_rb.tail++;
		if (sbus_rb.tail >= RING_BUFFER_SIZE)
			sbus_rb.tail = 0;
	}
	
	return cnt;
}

/**
 * 使能SBUS接收机
 */
void Sbus_EN(void)
{
    rt_pin_mode(SBUS_EN, PIN_MODE_OUTPUT);
	rt_pin_write(SBUS_EN, PIN_LOW);  // 使能接收机
}

/**
 * SBUS接收中断回调函数
 * 参数：
 *   dev: 设备句柄
 *   size: 接收数据大小
 * 返回值：RT_EOK
 */
static rt_err_t sbus_rx_ind(rt_device_t dev, rt_size_t size)
{	
	// 释放接收信号量
	rt_sem_release(&sbus_rx_pack_sem);
    return RT_EOK;
}

/**
 * SBUS初始化函数
 * 返回值：0表示成功
 */
uint8_t sbus_init(void)
{
	// 初始化环形缓冲区
	sbus_rb.head = sbus_rb.tail = 0;

	// 配置串口参数
	struct serial_configure sbus_config = RT_SERIAL_CONFIG_DEFAULT;
	sbus_dev = rt_device_find("uart5");
	if(sbus_dev == RT_NULL)
	{
        rt_kprintf("sbus device %s not found!\r\n", "uart5");
	}
	
	// 初始化信号量
	rt_sem_init(&sbus_rx_pack_sem, "rx5", 0, 0);
	// 设置接收回调
	rt_device_set_rx_indicate(sbus_dev, sbus_rx_ind);
	
	// 打开串口设备
	rt_device_open(sbus_dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX);
	// 配置SBUS特定参数
	sbus_config.baud_rate = 100000;        // SBUS波特率：100k
	sbus_config.stop_bits = UART_STOPBITS_2;  // 2个停止位
	sbus_config.data_bits = UART_WORDLENGTH_8B;  // 8个数据位
	sbus_config.parity = UART_PARITY_EVEN;       // 偶校验
	sbus_config.flowcontrol = UART_HWCONTROL_NONE;  // 无流控制
	
	// 应用配置
	if (RT_EOK != rt_device_control(sbus_dev, RT_DEVICE_CTRL_CONFIG,(void *)&sbus_config))
	{
		rt_kprintf("uart config baud rate failed.\n");
	}
	
	/* 初始化解码器 */
	partial_frame_count = 0;
	last_rx_time = time_nowUs();
	last_frame_time = last_rx_time;
	sbus_frame_drops = 0;
	
	return 0;
}

/**
 * 将数据存入环形缓冲区
 * 参数：
 *   data: 要存储的数据
 */
void get_sbus_rb(uint8_t data)
{
	sbus_rb.buff[sbus_rb.head] = data;  // 存储数据
	sbus_rb.head++;
	if (sbus_rb.head >= RING_BUFFER_SIZE)
		sbus_rb.head = 0;
		
	// 如果缓冲区已满，head会覆盖tail
	if( sbus_rb.head == sbus_rb.tail ) {
		// 这里可以添加缓冲区满的处理逻辑
	}
}

/**
 * SBUS主线程函数
 * 参数：
 *   parameter: 线程参数
 */
void sbus_main(void* parameter)
{	
	// 发布遥控器数据主题
	orb_advertise(ORB_ID(rc_combined), &rc_data);
	// 使能SBUS接收机
	Sbus_EN();
	// 初始化SBUS
	sbus_init();
	
	// 主循环
	while(1)
	{
		// 等待接收信号量
		if (rt_sem_take(&sbus_rx_pack_sem, 3) == RT_EOK){
			uint8_t ch;
			// 读取所有可用数据
			while(rt_device_read(sbus_dev, 0, &ch, 1)){
				get_sbus_rb(ch);  // 存入环形缓冲区
			}
			
			// 发送SBUS值到ORB主题
			send_sbus_value();
		}
	}
}
