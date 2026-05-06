/* 云台控制模块
 * 本模块通过串口控制舵机，实现云台的精确位置控制
 * 支持同步控制多个舵机的位置、速度、加速度和扭矩
 * 采用SCS协议与舵机通信
 */

#include "cloud.h"  // 云台控制头文件

// 全局变量定义
static rt_device_t servo_dev;   // 串口设备句柄
static uint8_t wBuf[128];       // 发送缓冲区
static uint8_t wLen = 0;        // 发送缓冲区长度

/**
 * 将16位数据拆分为高字节和低字节
 * 参数：
 *   DataL: 输出参数，存放高字节
 *   DataH: 输出参数，存放低字节
 *   Data: 输入数据
 */
void Host2SCS(uint8_t *DataL, uint8_t* DataH, int Data)
{
    *DataL = (Data >> 8);   // 获取高8位
    *DataH = (Data & 0xff); // 获取低8位
}

/**
 * 将数据写入发送缓冲区
 * 参数：
 *   nDat: 要写入的数据
 *   nLen: 数据长度
 * 返回值：当前缓冲区长度
 */
int writeSCS(unsigned char *nDat, int nLen)
{
    while(nLen--){
        if(wLen < sizeof(wBuf)){  // 检查缓冲区是否已满
            wBuf[wLen] = *nDat;   // 写入数据
            wLen++;               // 更新长度
            nDat++;               // 移动指针
        }
    }
    return wLen;  // 返回当前长度
}

/**
 * 构造并写入指令到缓冲区
 * 参数：
 *   ID: 舵机ID
 *   MemAddr: 内存地址
 *   nDat: 要写入的数据
 *   nLen: 数据长度
 *   Fun: 功能码
 */
void writeBuf(uint8_t ID, uint8_t MemAddr, uint8_t *nDat, uint8_t nLen, uint8_t Fun)
{
    uint8_t i;
    uint8_t msgLen = 2;  // 最小消息长度
    uint8_t bBuf[6];     // 指令缓冲区
    uint8_t CheckSum = 0; // 校验和
    
    // 构造包头
    bBuf[0] = 0xff;
    bBuf[1] = 0xff;
    bBuf[2] = ID;        // 舵机ID
    bBuf[4] = Fun;       // 功能码
    
    if(nDat){  // 如果有数据
        msgLen += nLen + 1;  // 消息长度 = 长度+ID+功能码+地址+数据+校验
        bBuf[3] = msgLen;    // 消息长度
        bBuf[5] = MemAddr;   // 内存地址
        writeSCS(bBuf, 6);   // 写入包头
    }else{  // 如果没有数据
        bBuf[3] = msgLen;    // 消息长度
        writeSCS(bBuf, 5);   // 写入包头
    }
    
    // 计算校验和
    CheckSum = ID + msgLen + Fun + MemAddr;
    if(nDat){  // 如果有数据，加入数据到校验和
        for(i = 0; i < nLen; i++){
            CheckSum += nDat[i];
        }
        writeSCS(nDat, nLen);  // 写入数据
    }
    
    CheckSum = ~CheckSum;  // 取反得到校验和
    writeSCS(&CheckSum, 1);  // 写入校验和
}

/**
 * 同步写入指令
 * 参数：
 *   ID[]: 舵机ID数组
 *   IDN: 舵机数量
 *   MemAddr: 内存地址
 *   nDat: 要写入的数据
 *   nLen: 每个舵机的数据长度
 */
void syncWrite(uint8_t ID[], uint8_t IDN, uint8_t MemAddr, uint8_t *nDat, uint8_t nLen)
{
    uint8_t mesLen = ((nLen + 1) * IDN + 4);  // 总消息长度
    uint8_t Sum = 0;  // 校验和
    uint8_t bBuf[7];  // 指令缓冲区
    uint8_t i, j;
    
    // 构造包头
    bBuf[0] = 0xff;    // 包头1
    bBuf[1] = 0xff;    // 包头2
    bBuf[2] = 0xfe;    // 广播ID
    bBuf[3] = mesLen;  // 消息长度
    bBuf[4] = INST_SYNC_WRITE;  // 同步写指令
    bBuf[5] = MemAddr;  // 内存地址
    bBuf[6] = nLen;     // 数据长度
    
    rt_thread_mdelay(1);  // 延时1ms
    writeSCS(bBuf, 7);    // 写入包头
    
    // 计算校验和初始值
    Sum = 0xfe + mesLen + INST_SYNC_WRITE + MemAddr + nLen;
    
    // 写入每个舵机的ID和数据
    for(i = 0; i < IDN; i++){
        writeSCS(&ID[i], 1);  // 写入舵机ID
        writeSCS(nDat + i * nLen, nLen);  // 写入舵机数据
        
        Sum += ID[i];  // 将ID加入校验和
        for(j = 0; j < nLen; j++){
            Sum += nDat[i * nLen + j];  // 将数据加入校验和
        }
    }
    
    Sum = ~Sum;  // 取反得到校验和
    writeSCS(&Sum, 1);  // 写入校验和
    
    // 通过串口发送缓冲区数据
    rt_device_write(servo_dev, 0, wBuf, wLen);
    wLen = 0;  // 重置缓冲区长度
}

/**
 * 扩展同步写入位置指令
 * 参数：
 *   ID[]: 舵机ID数组
 *   IDN: 舵机数量
 *   Position[]: 位置数组
 *   Speed[]: 速度数组
 *   ACC[]: 加速度数组
 *   Torque[]: 扭矩数组
 * 注意：
 *   - 位置值：负值表示反向，最高位表示方向
 *   - 速度值：控制舵机转动速度
 *   - 加速度值：控制舵机加速度
 *   - 扭矩值：控制舵机输出扭矩
 */
void SyncWritePosEx2(uint8_t ID[], uint8_t IDN, int16_t Position[], uint16_t Speed[], uint8_t ACC[], uint16_t Torque[])
{
    uint8_t offbuf[32 * 7];  // 数据缓冲区，最多32个舵机
    uint8_t i;
    uint16_t V;
    
    for(i = 0; i < IDN; i++){
        // 处理位置值，负值用最高位表示
        if(Position[i] < 0){
            Position[i] = -Position[i];  // 取绝对值
            Position[i] |= (1 << 15);    // 设置最高位表示负方向
        }
        
        // 处理速度值
        if(Speed){
            V = Speed[i];  // 使用提供的速度
        }else{
            V = 0;  // 默认速度为0
        }
        
        // 处理加速度值
        if(ACC){
            offbuf[i * 7] = ACC[i];  // 使用提供的加速度
        }else{
            offbuf[i * 7] = 0;  // 默认加速度为0
        }
        
        // 将位置、扭矩、速度拆分为字节
        Host2SCS(offbuf + i * 7 + 1, offbuf + i * 7 + 2, Position[i]);  // 位置
        Host2SCS(offbuf + i * 7 + 3, offbuf + i * 7 + 4, Torque[i]);    // 扭矩
        Host2SCS(offbuf + i * 7 + 5, offbuf + i * 7 + 6, V);            // 速度
    }
    
    // 同步写入数据
    syncWrite(ID, IDN, HLS_ACC, offbuf, 7);
}

/**
 * 云台控制主线程函数
 * 参数：
 *   parameter: 线程参数
 * 工作流程：
 *   1. 初始化串口设备
 *   2. 订阅控制模式主题
 *   3. 初始化舵机参数
 *   4. 根据控制模式控制云台转动
 */
void cloud_main(void* parameter)
{
    struct serial_configure servo_config = RT_SERIAL_CONFIG_DEFAULT;
    
    // 订阅控制模式主题
    rt_uint32_t mode_sub;
    mode_combined_s mode_raw = {0};
    orb_subscribe(ORB_ID(mode_combined), &mode_sub);
    
    // 查找并打开串口设备
    servo_dev = rt_device_find("uart3");
    if(servo_dev == RT_NULL)
    {
        rt_kprintf("serial device %s not found!\r\n", "uart3");
    }
    
    // 打开串口设备，使用DMA接收
    rt_device_open(servo_dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_DMA_RX);
    
    // 配置串口参数
    servo_config.baud_rate = BAUD_RATE_1000000;  // 波特率1Mbps
    if (RT_EOK != rt_device_control(servo_dev, RT_DEVICE_CTRL_CONFIG, (void *)&servo_config))
    {
        rt_kprintf("uart3 config baud rate failed.\n");
    }
    
    // 初始化舵机参数
    uint8_t ID[2];            // 舵机ID数组
    static int16_t Position[2];  // 位置数组
    uint16_t Speed[2];        // 速度数组
    uint8_t ACC[2];           // 加速度数组
    uint16_t Torque[2];       // 扭矩数组
    
    ID[0] = 1;  // 舵机ID1
    ID[1] = 2;  // 舵机ID2
    
    // 设置初始位置
    Position[0] = SCS1_MID_POSITION;  // 舵机1初始位置
    Position[1] = SCS2_MID_POSITION;  // 舵机2初始位置
    
    Speed[0] = 200;  // 速度V=60 * 0.732=43.92rpm
    Speed[1] = 200;  // 速度V=60 * 0.732=43.92rpm
    
    ACC[0] = 50;  // 加速度A=50 * 8.7deg/s^2
    ACC[1] = 50;  // 加速度A=50 * 8.7deg/s^2
    
    Torque[0] = 300;  // 扭矩电流T=500 * 6.5=3250mA
    Torque[1] = 300;  // 扭矩电流T=500 * 6.5=3250mA
    
    rt_thread_delay(2000);  // 延时2秒等待系统稳定
    
    // 发送初始位置指令
    SyncWritePosEx2(ID, 2, Position, Speed, ACC, Torque);
    
    // 主循环
    while(1)
    {
        // 检查并获取最新的控制模式
        if (orb_check(&mode_sub, 10) == RT_EOK) {            
            orb_copy(ORB_ID(mode_combined), &mode_raw);
        }
        
        /* 控制X轴舵机（水平方向）*/
        if(mode_raw.x_status == DO_MAX)  // 向右转动
        {
            // 右转
            Position[0] += 1;  // 增加位置值
            
            // 限制最大位置
            if(Position[0] >= SCS2_MAX_POSITION)
            {
                Position[0] = SCS2_MAX_POSITION;
            }
        }
        else if(mode_raw.x_status == DO_MIN)  // 向左转动
        {
            // 左转
            Position[0] -= 1;  // 减少位置值
            
            // 限制最小位置
            if(Position[0] <= SCS2_MIN_POSITION)
            {
                Position[0] = SCS2_MIN_POSITION;
            }
        }
        
        /* 控制Y轴舵机（垂直方向）*/
        if(mode_raw.y_status == DO_MAX)  // 向上转动
        {
            // 上转
            Position[1] += 1;  // 增加位置值
            
            // 限制最大位置
            if(Position[1] >= SCS1_MAX_POSITION)
            {
                Position[1] = SCS1_MAX_POSITION;
            }
        }
        else if(mode_raw.y_status == DO_MIN)  // 向下转动
        {
            // 下转
            Position[1] -= 1;  // 减少位置值
            
            // 限制最小位置
            if(Position[1] <= SCS1_MIN_POSITION)
            {
                Position[1] = SCS1_MIN_POSITION;
            }
        }
        
        // 发送控制指令
        SyncWritePosEx2(ID, 2, Position, Speed, ACC, Torque);
        
        // 延时5ms，控制频率约为200Hz
        rt_thread_delay(5);
    }
}
