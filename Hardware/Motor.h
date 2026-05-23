#ifndef __MOTOR_H__
#define __MOTOR_H__

typedef struct{
	int PWM_Left;
	int PWM_Right;	
}PWM;

void Motor_Init(void);
void Set_PWM_Left(PWM* pwm);
void Set_PWM_Right(PWM* pwm);
#endif
