#ifndef __CLOUD_2806_H
#define __CLOUD_2806_H

#include "common.h"
#include <agile_modbus.h>

#define SERVO_X_ID 1
#define SERVO_Y_ID 2

#define X_MIN_POSITION  6144    //最小位置
#define X_MID_POSITION  8192    //中间位置
#define X_MAX_POSITION  10240    //最大位置

#define Y_MIN_POSITION  5192   //最小位置
#define Y_MID_POSITION  8192    //中间位置
#define Y_MAX_POSITION  11192   //最大位置


#define MOTOR_PROTOCOL_HEADER_TX 0x3E    /* 主机包头 */
#define MOTOR_PROTOCOL_HEADER_RX 0x3C    /* 从机应答包头 */
#define MOTOR_CMD_ABSOLUTE_POS   0x55    /* 绝对值位置控制命令码 */
#define MOTOR_CMD_READ_REALTIME  0x0B    /* 读取电机系数实时数据 */
#define MOTOR_CMD_READ_ENCODER   0x2F    /* 读取编码器数据 */
#define MOTOR_CMD_CLOSE_MOTOR    0x50    /* 关闭带你就 */
#define MOTOR_CMD_SPEED_CTRL     0x54    /* 速度闭环控制 */
#define MOTOR_COUNTS_PER_REV     16384   /* 电机旋转一圈Count值 */

typedef struct
{
    struct
    {
        int16_t err;     /* 错误码 */
        int16_t speed;   /* 速度 */
    } motor_left;
    
    struct
    {
        int16_t err;     /* 错误码 */
        int16_t speed;   /* 速度 */
    } motor_right;
} motor_fback_combined_s;

//实时数据结构体
typedef struct
{
    uint16_t single_round;     /* 单圈绝对值计数 */
    int32_t multi_round;       /* 多圈绝对值计数 */
    float speed_rpm;           /* 速度(RPM) */
    float voltage;             /* 电压(V) */
    float current;             /* 电流(A) */
    float temperature;         /* 温度(°C) */
} motor_realtime_data_t;

/* 电机编码器数据结构体 */
typedef struct
{
    uint16_t single_round;     /* 单圈绝对值计数 */
    float single_angle;        /* 单圈角度(度) */
    int32_t multi_round;       /* 多圈绝对值计数 */
    float multi_angle;         /* 多圈角度(度) */
    float speed_rpm;           /* 速度(RPM) */
} motor_encoder_data_t;

void cloud_2806_main(void* parameter);
#endif

