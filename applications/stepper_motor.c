#include "stepper_motor.h"

#define PWM1_DEV_NAME        "pwm3"
#define PWM2_DEV_NAME        "pwm4" 
#define PWM1_DEV_CHANNEL     4        
#define PWM2_DEV_CHANNEL     1

#define PWM_FREQ_MIN         0       
#define PWM_FREQ_MAX         100000  		 //100Khz 
#define PWM_PERIOD			 1000000000      //单位ns   

#define PWM_FREQ_CALC(freq) (PWM_PERIOD/freq)
struct rt_device_pwm *pwm1_dev;
struct rt_device_pwm *pwm2_dev;
//顺时针
void EN(uint8_t motor_num)
{
		 if(motor_num==1)
		 {
				rt_pin_write(MOTOR1_EN, PIN_HIGH);
		 }else if(motor_num == 2)
		 {
				rt_pin_write(MOTOR2_EN, PIN_HIGH);
		 }
}

//逆时针
void DISEN(uint8_t motor_num)
{
		 if(motor_num==1)
		 {
				rt_pin_write(MOTOR1_EN, PIN_LOW);
		 }else if(motor_num == 2)
		 {
				rt_pin_write(MOTOR2_EN, PIN_LOW);
		 }
}

void CCW(uint8_t motor_num)
{
         if(motor_num==1)
		 {
				rt_pin_write(MOTOR1_CW_CCW, PIN_HIGH);
		 }else if(motor_num == 2)
		 {
				rt_pin_write(MOTOR2_CW_CCW, PIN_HIGH);
		 }
}
//顺时针
void CW(uint8_t motor_num)
{
		 if(motor_num==1)
		 {
				rt_pin_write(MOTOR1_CW_CCW, PIN_LOW);
		 }else if(motor_num == 2)
		 {
				rt_pin_write(MOTOR2_CW_CCW, PIN_LOW);
		 }
}

int pwm_freq_set(uint8_t channel,struct rt_device_pwm *dev, rt_uint32_t freq)
{
		uint32_t period = PWM_FREQ_CALC(freq);
		if (freq < PWM_FREQ_MIN || freq > PWM_FREQ_MAX)
		{
			return -RT_ERROR;
		}     
		rt_pwm_set(dev, channel, period, period / 2);                    
		
		return RT_EOK;
}
void Motor_Init(void)
{	 
		 rt_pin_mode(MOTOR1_EN, PIN_MODE_OUTPUT);
		 rt_pin_mode(MOTOR2_EN, PIN_MODE_OUTPUT);
		 rt_pin_mode(MOTOR1_CW_CCW, PIN_MODE_OUTPUT);
		 rt_pin_mode(MOTOR2_CW_CCW, PIN_MODE_OUTPUT);
		 EN(MOTOR1);
		 CW(MOTOR1);
		 EN(MOTOR2);
	     CW(MOTOR2);
}

uint32_t motor_rpm_to_freq(float rpm)
{	
		uint32_t freq = 0;
		if(rpm > MAX_RMP)
		{
			rpm = MAX_RMP;
		}
	  freq = ((MAX_HZ/MAX_RMP)*rpm);
		if(freq<100)
		{
			freq = 0;
		}
		else if(freq >MAX_HZ)
		{
			freq = MAX_HZ;
		}
		return freq;
}

uint32_t velocity_to_freq(float velocity)
{
		uint32_t freq = 0;
	  float rpm = (velocity/(DL/2))/(2*PI)*60*ONE_RATIO*TWO_RATIO;
	  if(velocity >MAX_VEL)
		{
			velocity = MAX_VEL;
		}
		freq = motor_rpm_to_freq(rpm);
		return freq;
}
void stepper_motor_main(void *parameter)
{	
		
		rt_uint32_t mode_sub;
		mode_combined_s mode_raw = {0};
		orb_subscribe(ORB_ID(mode_combined),&mode_sub);	
	  
		rt_uint32_t manual_mode_sub;
		manual_mode_combined_s manual_mode_raw = {0};
		orb_subscribe(ORB_ID(manual_mode_combined),&manual_mode_sub);	
		
		rt_uint32_t auto_mode_sub;
		auto_mode_combined_s auto_mode_raw = {0};
		orb_subscribe(ORB_ID(auto_mode_combined),&auto_mode_sub);	
		
		rt_uint32_t check_sub = 0;
		orb_subscribe(ORB_ID(check_combined),&check_sub);
		check_combined_s check_raw;
		check_raw.rc = ERR;
	
		Motor_Init();
	 
		pwm1_dev = (struct rt_device_pwm *)rt_device_find(PWM1_DEV_NAME);
		if (pwm1_dev == RT_NULL)
		{
			rt_kprintf("pwm1 sample run failed! can't find %s device!\n", PWM1_DEV_NAME);
			return;
		}
		rt_pwm_enable(pwm1_dev, PWM1_DEV_CHANNEL);   

			
			pwm2_dev = (struct rt_device_pwm *)rt_device_find(PWM2_DEV_NAME);
		if (pwm2_dev == RT_NULL)
		{
			rt_kprintf("pwm2 sample run failed! can't find %s device!\n", PWM2_DEV_NAME);
			return;
		}
		rt_pwm_enable(pwm2_dev, PWM2_DEV_CHANNEL); 
		pwm_freq_set(PWM1_DEV_CHANNEL,pwm1_dev, PWM_FREQ_MIN);
		pwm_freq_set(PWM2_DEV_CHANNEL,pwm2_dev, PWM_FREQ_MIN);

		while(1)
		{			
				if (orb_check(&mode_sub,10) == RT_EOK) {			
						orb_copy(ORB_ID(mode_combined), &mode_raw);					
				}					
				if(mode_raw.control_mode == JWFX_MANUAL_MODE)
				{
						if (orb_check(&check_sub,0) == RT_EOK) {			
								orb_copy(ORB_ID(check_combined), &check_raw);
						}
						if (orb_check(&manual_mode_sub,0) == RT_EOK) {			
								orb_copy(ORB_ID(manual_mode_combined), &manual_mode_raw);			
						}
						if(check_raw.rc == ERR)
						{					
								pwm_freq_set(PWM1_DEV_CHANNEL,pwm1_dev, 0);
								pwm_freq_set(PWM2_DEV_CHANNEL,pwm2_dev, 0);
						}
						else
						{				
								
								if(manual_mode_raw.left_Velocity<0)
								{
										 CCW(MOTOR1);
								}
								else
								{
										 CW(MOTOR1);
								}							
								if(manual_mode_raw.right_Velocity<0)
								{
										 CCW(MOTOR2);
								}
								else
								{
										 CW(MOTOR2);
								}				
								pwm_freq_set(PWM1_DEV_CHANNEL,pwm1_dev, velocity_to_freq(fabs(manual_mode_raw.left_Velocity)));
								pwm_freq_set(PWM2_DEV_CHANNEL,pwm2_dev, velocity_to_freq(fabs(manual_mode_raw.right_Velocity)));								
						}				
				}
				else if(mode_raw.control_mode == JWFX_AUTO_MODE)
				{
						if (orb_check(&auto_mode_sub,0) == RT_EOK) {			
								orb_copy(ORB_ID(auto_mode_combined), &auto_mode_raw);				
						}
						if(auto_mode_raw.left_Velocity<0)
						{
								 CCW(MOTOR1);
						}
						else
						{
								 CW(MOTOR1);
						}							
						if(auto_mode_raw.right_Velocity<0)
						{
								 CCW(MOTOR2);
						}
						else
						{
								 CW(MOTOR2);
						}				
						pwm_freq_set(PWM1_DEV_CHANNEL,pwm1_dev, velocity_to_freq(fabs(auto_mode_raw.left_Velocity)));
						pwm_freq_set(PWM2_DEV_CHANNEL,pwm2_dev, velocity_to_freq(fabs(auto_mode_raw.right_Velocity)));		
				}
				
		}

}
