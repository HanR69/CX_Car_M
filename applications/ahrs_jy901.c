#include "ahrs_jy901.h"

ORB_DEFINE(imu_combined,imu_combined_s);
static imu_combined_s imu_data = {0};

static rt_device_t imu_dev;
struct rt_semaphore imu_rx_pack_sem;
struct rt_semaphore imu_tx_pack_sem;

struct STime		stcTime;
struct SAcc 		stcAcc;
struct SGyro 		stcGyro;
struct SAngle 	stcAngle;
struct SMag 		stcMag;
struct SDStatus stcDStatus;
struct SPress 	stcPress;
struct SLonLat 	stcLonLat;
struct SGPSV 		stcGPSV;
struct SQ       stcQ;

//CopeSerialData为串口2中断调用函数，串口每收到一个数据，调用一次这个函数。
void CopeSerial2Data(unsigned char ucData)
{
	static unsigned char ucRxBuffer[250];
	static unsigned char ucRxCnt = 0;	
	
	ucRxBuffer[ucRxCnt++]=ucData;	//将收到的数据存入缓冲区中
	if (ucRxBuffer[0]!=0x55) //数据头不对，则重新开始寻找0x55数据头
	{
		ucRxCnt=0;
		return;
	}
	if (ucRxCnt<11) {return;}//数据不满11个，则返回
	else
	{
		switch(ucRxBuffer[1])//判断数据是哪种数据，然后将其拷贝到对应的结构体中，有些数据包需要通过上位机打开对应的输出后，才能接收到这个数据包的数据
		{
			case 0x50:	memcpy(&stcTime,&ucRxBuffer[2],8);break;//memcpy为编译器自带的内存拷贝函数，需引用"string.h"，将接收缓冲区的字符拷贝到数据结构体里面，从而实现数据的解析。
			case 0x51:	memcpy(&stcAcc,&ucRxBuffer[2],8);break;
			case 0x52:	memcpy(&stcGyro,&ucRxBuffer[2],8);break;
			case 0x53:	memcpy(&stcAngle,&ucRxBuffer[2],8);break;
			case 0x54:	memcpy(&stcMag,&ucRxBuffer[2],8);break;
			case 0x55:	memcpy(&stcDStatus,&ucRxBuffer[2],8);break;
			case 0x56:	memcpy(&stcPress,&ucRxBuffer[2],8);break;
			case 0x57:	memcpy(&stcLonLat,&ucRxBuffer[2],8);break;
			case 0x58:	memcpy(&stcGPSV,&ucRxBuffer[2],8);break;
			case 0x59:	memcpy(&stcQ,&ucRxBuffer[2],8);break;
		}
		
		imu_data.accel_x = (float)stcAcc.a[0]/32768*16.0f;
		imu_data.accel_y = (float)stcAcc.a[1]/32768*16.0f;
		imu_data.accel_z= (float)stcAcc.a[2]/32768*16.0f;
		imu_data.gyro_x= (float)stcGyro.w[0]/32768*2000.0f;
		imu_data.gyro_y= (float)stcGyro.w[1]/32768*2000.0f;
		imu_data.gyro_z= (float)stcGyro.w[2]/32768*2000.0f;
		orb_publish(ORB_ID(imu_combined),&imu_data);	
		ucRxCnt=0;//清空缓存区
	}
}

rt_err_t imu_serial_tx_done(rt_device_t dev, void * buffer)
{
	rt_sem_release(&imu_tx_pack_sem);
	return RT_EOK;
}

static rt_err_t imu_serial_rx_ind(rt_device_t dev, rt_size_t size)
{	
	rt_sem_release(&imu_rx_pack_sem);

    return RT_EOK;
}


void imu_main(void* parameter)
{
		struct serial_configure imu_config = RT_SERIAL_CONFIG_DEFAULT;
		imu_dev = rt_device_find("uart2"); 
	
		if(imu_dev == RT_NULL)
		{
			rt_kprintf("serial device %s not found!\r\n", "uart2");
		}
		orb_advertise(ORB_ID(imu_combined),&imu_data);
		rt_sem_init(&imu_rx_pack_sem, "rx2", 0, 0);
		rt_sem_init(&imu_tx_pack_sem, "tx2", 0, RT_IPC_FLAG_FIFO);
		
		rt_device_set_rx_indicate(imu_dev, imu_serial_rx_ind);
		rt_device_set_tx_complete(imu_dev, imu_serial_tx_done);
		rt_device_open(imu_dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_DMA_RX);
		imu_config.baud_rate = BAUD_RATE_9600;
		if (RT_EOK != rt_device_control(imu_dev, RT_DEVICE_CTRL_CONFIG,(void *)&imu_config))
		{
			rt_kprintf("uart config baud rate failed.\n");
		}

		while (1)
		{
					if (rt_sem_take(&imu_rx_pack_sem, 20) == RT_EOK){
						uint8_t ch;
						while(rt_device_read(imu_dev , 0 , &ch , 1)){	
								CopeSerial2Data(ch);												
						}				
					}
					orb_publish(ORB_ID(imu_combined),&imu_data);	
		}
}
