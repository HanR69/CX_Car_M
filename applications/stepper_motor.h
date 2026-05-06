#ifndef __STEPPER_H__
#define __STEPPER_H__

#include "common.h"
#define MOTOR1 1
#define MOTOR2 2
#define MOTOR3 3
#define MOTOR4 4

#define MOTOR1_EN  GET_PIN(B, 7)
#define MOTOR2_EN  GET_PIN(B, 0)
#define MOTOR1_CW_CCW  GET_PIN(B, 15)
#define MOTOR2_CW_CCW  GET_PIN(B, 14)

void stepper_motor_main(void *parameter);
#endif
