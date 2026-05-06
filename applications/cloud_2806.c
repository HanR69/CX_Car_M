#include "cloud_2806.h"

static rt_device_t rs485_dev;
static rt_device_t _dev = RT_NULL;
static rt_sem_t _rx_sem = RT_NULL;

static uint8_t motor_pkg_seq = 0; //°üÐòÁÐºÅ


static rt_err_t rs485_ind_cb(rt_device_t dev, rt_size_t size)
{
    rt_sem_release(_rx_sem);

    return RT_EOK;
}
int rs485_send(uint8_t *buf, int len)
{
    if (_dev == RT_NULL) return 0;
    return rt_device_write(_dev, 0, buf, len);
}
//Ð£Ñé¼ÆËãCRC16
static uint16_t motor_crc16_modbus(const uint8_t *data, uint16_t length)
{
    uint16_t crc = 0xFFFF;
    uint16_t i, j;
    
    for (i = 0; i < length; i++)
    {
        crc ^= data[i];
        for (j = 0; j < 8; j++)
        {
            if (crc & 0x0001)
            {
                crc >>= 1;
                crc ^= 0xA001;
            }
            else
            {
                crc >>= 1;
            }
        }
    }
    return crc;
}
//½ÓÊÕº¯Êý
int rs485_receive(uint8_t *buf, int bufsz, int timeout, int bytes_timeout)
{
    int len = 0;
    rt_tick_t start_tick = rt_tick_get();
    
    if (_dev == RT_NULL) return 0;
    
    while(1)
    {
        rt_sem_control(_rx_sem, RT_IPC_CMD_RESET, RT_NULL);
        
        int rc = rt_device_read(_dev, 0, buf + len, bufsz);
        if(rc > 0)
        {
            timeout = bytes_timeout; 
            start_tick = rt_tick_get();
            len += rc;
            bufsz -= rc;
            if(bufsz == 0) break;  
            continue;
        }
        
        if ((rt_tick_get() - start_tick) > rt_tick_from_millisecond(timeout))
            break;
            
      
        if(rt_sem_take(_rx_sem, rt_tick_from_millisecond(10)) != RT_EOK)
        {
            if ((rt_tick_get() - start_tick) > rt_tick_from_millisecond(timeout))
                break;
        }
    }
    
    return len;
}
int rs485_init(void)
{
    struct serial_configure config = RT_SERIAL_CONFIG_DEFAULT;
    
    _rx_sem = rt_sem_create("rs485", 0, RT_IPC_FLAG_FIFO);
    if(_rx_sem == RT_NULL)
    {
        rt_kprintf("create rx_sem failed.\n");
        return -RT_ERROR;
    }
    
    _dev = rt_device_find("uart2");
    if (_dev == RT_NULL)
    {
        rt_kprintf("can't find device uart2.\n");
        rt_sem_delete(_rx_sem);
        return -RT_ERROR;
    }
    
    config.baud_rate = BAUD_RATE_19200;  
    config.data_bits = DATA_BITS_8;      
    config.stop_bits = STOP_BITS_1;     
    config.bufsz = 1024;                 
    config.parity = PARITY_NONE;        
    
    rt_device_control(_dev, RT_DEVICE_CTRL_CONFIG, &config);
    
    rt_device_set_rx_indicate(_dev, rs485_ind_cb);
    
    rt_device_open(_dev, RT_DEVICE_OFLAG_RDWR | RT_DEVICE_FLAG_INT_RX);
    
    rt_kprintf("RS485 initialized successfully.\n");
    return RT_EOK;
}

int read_data(agile_modbus_t *ctx,int id,int addr, uint16_t *hold_register,int nb)
{
				int send_len;
				int read_len;
				int rc;

				agile_modbus_set_slave(ctx, id);
			
        send_len = agile_modbus_serialize_read_registers(ctx, addr, nb);   
        rs485_send(ctx->send_buf, send_len);
        read_len = rs485_receive(ctx->read_buf, ctx->read_bufsz, 50, 20);
				
        if (read_len == 0)
        {
         //   rt_kprintf("address 1 Receive timeout.");
            return -1;
        }

        rc = agile_modbus_deserialize_read_registers(ctx, read_len, hold_register);
        if (rc < 0)
        {
//            rt_kprintf("address 1 Receive failed.");
//            if (rc != -1)
//                rt_kprintf("Error code:%d", -128 - rc);
            return -2;
        }
				return 0;
}

int write_data(agile_modbus_t *ctx,int id,int addr, const uint16_t value)
{
			int send_len;
			int read_len;
			int rc;
			agile_modbus_set_slave(ctx, id);
		  send_len = agile_modbus_serialize_write_register(ctx, addr, value);
			rs485_send(ctx->send_buf, send_len);
			read_len  = rs485_receive(ctx->read_buf, ctx->read_bufsz, 20, 20);
			if (read_len == 0)
			{
					return -1;
			}

			rc = agile_modbus_deserialize_write_bits(ctx, read_len);

			if (rc < 0)
			{
					return -2;
			}
			return 0;
}

//½Ç¶È×ª»»ÎªCountÖµ
static uint32_t angle_to_counts(float angle_degrees)
{
    while (angle_degrees < 0) angle_degrees += 360.0f;
    while (angle_degrees >= 360.0f) angle_degrees -= 360.0f;
    
    return (uint32_t)(angle_degrees * MOTOR_COUNTS_PER_REV / 360.0f);
}
//Count Öµ×ª»»½Ç¶È
static float counts_to_angle(uint32_t counts)
{
    return (counts * 360.0f) / MOTOR_COUNTS_PER_REV;
}

//·¢ËÍ×Ô¶¨Òåµç»úÐ­ÒéÃüÁî
static int motor_send_custom_command(uint8_t addr, uint8_t cmd, 
                                     const uint8_t *data, uint8_t data_len,
                                     uint8_t *rx_buf, int rx_buf_size)
{
    uint8_t tx_buf[64];
    uint16_t crc_result;
    int tx_len = 0;
    
    /* ¹¹½¨·¢ËÍÊý¾Ý°ü */
    tx_buf[tx_len++] = MOTOR_PROTOCOL_HEADER_TX;  /* °üÍ· */
    tx_buf[tx_len++] = motor_pkg_seq++;           /* ÏµÁÐºÅ */
    tx_buf[tx_len++] = addr;                      /* Éè±¸µØÖ· */
    tx_buf[tx_len++] = cmd;                       /* ÃüÁîÂë */
    tx_buf[tx_len++] = data_len;                  /* Êý¾Ý°ü³¤¶È */
    
    /* ¸´ÖÆÊý¾Ý×Ö¶Î */
    if (data_len > 0 && data != NULL)
    {
        for (int i = 0; i < data_len; i++)
        {
            tx_buf[tx_len++] = data[i];
        }
    }
    
    crc_result = motor_crc16_modbus(tx_buf, tx_len);
    tx_buf[tx_len++] = crc_result & 0xFF;        
    tx_buf[tx_len++] = (crc_result >> 8) & 0xFF; 
    
    int sent = rs485_send(tx_buf, tx_len);
    if (sent != tx_len)
    {
        rt_kprintf("Motor 0x%02X: Send failed, sent %d/%d bytes\n", addr, sent, tx_len);
        return -1;
    }
    
    int rx_len = rs485_receive(rx_buf, rx_buf_size, 100, 20);
    if (rx_len <= 0)
    {
        rt_kprintf("Motor 0x%02X: No response (timeout)\n", addr);
        return -2;
    }
    
    if (rx_len < 7)  
    {
        rt_kprintf("Motor 0x%02X: Response too short (%d bytes)\n", addr, rx_len);
        return -3;
    }
    
    if (rx_buf[0] != MOTOR_PROTOCOL_HEADER_RX)
    {
        rt_kprintf("Motor 0x%02X: Invalid response header 0x%02X\n", addr, rx_buf[0]);
        return -4;
    }
    
    uint16_t crc_recv = rx_buf[rx_len-2] | (rx_buf[rx_len-1] << 8);
    uint16_t crc_calc = motor_crc16_modbus(rx_buf, rx_len-2);
    
    if (crc_calc != crc_recv)
    {
        rt_kprintf("Motor 0x%02X: CRC error, calc=0x%04X, recv=0x%04X\n", 
                  addr, crc_calc, crc_recv);
        return -5;
    }
    
    return rx_len; 
}
//ÉèÖÃµç»ú¾ø¶Ô½Ç¶È
int motor_set_absolute_angle(uint8_t addr, float angle_degrees)
{
    uint8_t tx_data[4];
    uint8_t rx_buf[32];
    uint32_t target_counts;
    
    target_counts = angle_to_counts(angle_degrees);
    rt_kprintf("Motor 0x%02X: Set absolute angle %.2f° -> %lu Counts\n", 
              addr, angle_degrees, target_counts);
    
    tx_data[0] = (target_counts >> 0) & 0xFF;   /* µÍ×Ö½Ú1 */
    tx_data[1] = (target_counts >> 8) & 0xFF;   /* ×Ö½Ú2 */
    tx_data[2] = (target_counts >> 16) & 0xFF;  /* ×Ö½Ú3 */
    tx_data[3] = (target_counts >> 24) & 0xFF;  /* ¸ß×Ö½Ú4 */
    

    int rx_len = motor_send_custom_command(addr, MOTOR_CMD_ABSOLUTE_POS, 
                                          tx_data, 4, rx_buf, sizeof(rx_buf));
    if (rx_len < 0)
    {
        rt_kprintf("Motor 0x%02X: Failed to set absolute angle\n", addr);
        return -1;
    }

    if (rx_len >= 15) 
    {
       
        uint16_t current_counts = rx_buf[5] | (rx_buf[6] << 8);
        float current_angle = counts_to_angle(current_counts);
        rt_kprintf("Motor 0x%02X: Current angle %.2f°\n", addr, current_angle);
    }
    
    rt_kprintf("Motor 0x%02X: Absolute angle set successfully\n", addr);
    return 0;
}
//Éè¼Æµç»úËÙ¶È
int motor_set_speed(uint8_t addr, float speed_rpm)
{
    uint8_t tx_data[2];
    uint8_t rx_buf[32];
    int16_t target_speed;
    
    target_speed = (int16_t)(speed_rpm * 10.0f);
    
    tx_data[0] = target_speed & 0xFF;       
    tx_data[1] = (target_speed >> 8) & 0xFF;  
    
    rt_kprintf("Motor 0x%02X: Set speed %.1f RPM\n", addr, speed_rpm);
    

    int rx_len = motor_send_custom_command(addr, MOTOR_CMD_SPEED_CTRL, 
                                          tx_data, 2, rx_buf, sizeof(rx_buf));
    
    return (rx_len < 0) ? -1 : 0;
}


int motor_stop(uint8_t addr)
{
    uint8_t rx_buf[32];
    
    rt_kprintf("Motor 0x%02X: Stopping\n", addr);
    
   
    int rx_len = motor_send_custom_command(addr, MOTOR_CMD_CLOSE_MOTOR, 
                                          NULL, 0, rx_buf, sizeof(rx_buf));
    
    return (rx_len < 0) ? -1 : 0;
}
//¶ÁÈ¡µç»úÊµÊ±Êý¾Ý
int motor_read_realtime_data(uint8_t addr, motor_realtime_data_t *data)
{
    uint8_t rx_buf[32];
    

    int rx_len = motor_send_custom_command(addr, MOTOR_CMD_READ_REALTIME, 
                                          NULL, 0, rx_buf, sizeof(rx_buf));
    if (rx_len < 0) return -1;
    

    if (rx_len >= 20)
    {

        if (data != NULL)
        {
            data->single_round = rx_buf[5] | (rx_buf[6] << 8);
            
            data->multi_round = (rx_buf[7]) | (rx_buf[8] << 8) | 
                               (rx_buf[9] << 16) | (rx_buf[10] << 24);
            
            data->speed_rpm = (int16_t)(rx_buf[11] | (rx_buf[12] << 8)) * 0.1f;
            
      
            data->voltage = rx_buf[13] * 0.2f;
            
         
            data->current = rx_buf[14] * 0.03f;
            
        
            data->temperature = rx_buf[15] * 0.4f;
        }
        
        return 0;
    }
    
    return -2;
}

//¶ÁÈ¡±àÂëÆ÷Êý¾Ý
int motor_read_encoder_data(uint8_t addr, motor_encoder_data_t *data)
{
    uint8_t rx_buf[32];
    

    int rx_len = motor_send_custom_command(addr, MOTOR_CMD_READ_ENCODER, 
                                          NULL, 0, rx_buf, sizeof(rx_buf));
    if (rx_len < 0) return -1;
    

    if (rx_len >= 15) 
    {
        if (data != NULL)
        {
  
            data->single_round = rx_buf[5] | (rx_buf[6] << 8);
            data->single_angle = counts_to_angle(data->single_round);
            
     
            data->multi_round = (rx_buf[7]) | (rx_buf[8] << 8) | 
                               (rx_buf[9] << 16) | (rx_buf[10] << 24);
            data->multi_angle = counts_to_angle(data->multi_round);
            
      
            data->speed_rpm = (int16_t)(rx_buf[11] | (rx_buf[12] << 8)) * 0.1f;
        }
        
        return 0;
    }
    
    return -2;
}


void cloud_2806_main(void* parameter)
{
		rt_uint32_t mode_sub;
	
		mode_combined_s mode_raw = {0};
	
		orb_subscribe(ORB_ID(mode_combined),&mode_sub);	
		
		rs485_init();
		
		static int16_t Position[2];
		
		Position[0] = X_MID_POSITION;  //³õÊ¼Î»ÖÃ
		Position[1] = Y_MID_POSITION;	//³õÊ¼Î»ÖÃ

		while(1)
		{
				if (orb_check(&mode_sub,10) == RT_EOK) {			
						orb_copy(ORB_ID(mode_combined), &mode_raw);	
				}	
				if(mode_raw.x_status == DO_MAX)
				{
						//ÓÒ×ª
						Position[0]+=1;
						if(Position[0] >= Y_MAX_POSITION)
						{
							Position[0] = Y_MAX_POSITION;
						}
				}
				else if(mode_raw.x_status == DO_MIN)
				{
						//×ó×ª
						Position[0]-=1;
						if(Position[0] <= Y_MIN_POSITION)
						{
							Position[0] = Y_MIN_POSITION;
						}
				}

				
				if(mode_raw.y_status == DO_MAX)
				{
						//ÉÏ×ª
						Position[1]+=1;
						if(Position[1] >= X_MAX_POSITION)
						{
							Position[1] = X_MAX_POSITION;
						}
				}
				else if(mode_raw.y_status == DO_MIN)
				{
						//ÏÂ×ª
						Position[1]-=1;
						if(Position[1] <= X_MIN_POSITION)
						{
							Position[1] = X_MIN_POSITION;
						}				
				}
				motor_set_absolute_angle(SERVO_X_ID, Position[0]);
				motor_set_absolute_angle(SERVO_Y_ID, Position[1]);
				rt_thread_delay(5);
		}
}

