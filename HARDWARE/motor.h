#ifndef __MOTOR_H
#define __MOTOR_H

#include "system.h"
#include <sys.h>

/*--------Motor_A control pins--------*/
#define PWM_PORTA1 GPIOB			 //PWMA
#define PWM_PIN_A1 GPIO_Pin_8 //PWMA
#define PWMA1 	  TIM10->CCR1	 //PWMA

#define PWM_PORTA2 GPIOB			 //PWMA
#define PWM_PIN_A2 GPIO_Pin_9 //PWMA
#define PWMA2 	  TIM11->CCR1	 //PWMA
/*------------------------------------*/

/*--------Motor_B control pins--------*/
#define PWM_PORTB1 GPIOE			 //PWMB
#define PWM_PIN_B1 GPIO_Pin_5 //PWMB
#define PWMB1 	  TIM9->CCR1	 //PWMB

#define PWM_PORTB2 GPIOE			 //PWMB
#define PWM_PIN_B2 GPIO_Pin_6 //PWMB
#define PWMB2 	  TIM9->CCR2	 //PWMB

/*------------------------------------*/

/*--------Motor_C control pins--------*/
#define PWM_PORTC1 GPIOE			 //PWMC
#define PWM_PIN_C1 GPIO_Pin_11 //PWMC
#define PWMC1 	  TIM1->CCR2	 //PWMC

#define PWM_PORTC2 GPIOE			 //PWMC
#define PWM_PIN_C2 GPIO_Pin_9 //PWMC
#define PWMC2 	  TIM1->CCR1	 //PWMC

/*------------------------------------*/

/*--------Motor_D control pins--------*/
#define PWM_PORTD1 GPIOE			 //PWMD
#define PWM_PIN_D1 GPIO_Pin_14 //PWMD
#define PWMD1 	  TIM1->CCR4	 //PWMD

#define PWM_PORTD2 GPIOE			 //PWMD
#define PWM_PIN_D2 GPIO_Pin_13 //PWMD
#define PWMD2 	  TIM1->CCR3	 //PWMD

/*------------------------------------*/
#define EN     PDin(3)  

#define Servo_PWM  TIM12->CCR2
#define SERVO_INIT 1500  //Servo zero point //������

void Enable_Pin(void);
void Servo_PWM_Init(u16 arr,u16 psc);
void TIM1_PWM_Init(u16 arr,u16 psc);
void TIM9_PWM_Init(u16 arr,u16 psc);
void TIM10_PWM_Init(u16 arr,u16 psc);
void TIM11_PWM_Init(u16 arr,u16 psc);			

// 添加BLDC无刷电机相关定义
#define BLDC_MOTOR1_PWM   PBout(15)  // 电机1 PWM接口
#define BLDC_MOTOR2_PWM   PBout(14)  // 电机2 PWM接口
#define BLDC_MOTOR3_PWM   PCout(9)   // 电机3 PWM接口

#define BLDC_MOTOR1_DIR   PAout(2)   // 电机1 方向控制
#define BLDC_MOTOR1_STOP  PAout(3)   // 电机1 停止控制
#define BLDC_MOTOR2_STOP  PAout(6)   // 电机2 停止控制
#define BLDC_MOTOR3_STOP  PAout(7)   // 电机3 停止控制

// BLDC电机初始化函数声明
void BLDC_Motor_Init(void);

// BLDC电机控制函数声明
void BLDC_Set_Motor(uint8_t motor_id, uint8_t speed);
void BLDC_Set_Motor1_Direction(uint8_t direction);
void BLDC_Stop_All_Motors(void);

#endif
