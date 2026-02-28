#include "balance.h"

int Time_count=0; //Time variable //ʱʱ

// Robot mode is wrong to detect flag bits
//ģʽǷ־λ
int robot_mode_check_flag=0; 

short test_num;

Encoder OriginalEncoder; //Encoder raw data //ԭʼ

u8 command_lost_count=0; //ڡCANصʧʱʧ1ֹͣ
/**************************************************************************
Function: The inverse kinematics solution is used to calculate the target speed of each wheel according to the target speed of three axes
Input   : X and Y, Z axis direction of the target movement speed
Output  : none
ܣ˶ѧ⣬ĿٶĿת
ڲXYZ᷽Ŀ˶ٶ
ֵ  
**************************************************************************/
void Drive_Motor(float Vx,float Vy,float Vz)
{
		float amplitude=3.5; //Wheel target speed limit //Ŀٶ޷
	
	  //Speed smoothing is enabled when moving the omnidirectional trolley
	  //ȫƶСſٶƽ
	  if(Car_Mode==Mec_Car||Car_Mode==Omni_Car)
		{
			Smooth_control(Vx,Vy,Vz); //Smoothing the input speed //ٶȽƽ
  
      //Get the smoothed data 
			//ȡƽ			
			Vx=smooth_control.VX;     
			Vy=smooth_control.VY;
			Vz=smooth_control.VZ;
		}
		
		//Mecanum wheel car
	  //ķС
	  if (Car_Mode==Mec_Car) 
    {
			//Inverse kinematics //˶ѧ
			MOTOR_A.Target   = +Vy+Vx-Vz*(Axle_spacing+Wheel_spacing);
			MOTOR_B.Target   = -Vy+Vx-Vz*(Axle_spacing+Wheel_spacing);
			MOTOR_C.Target   = +Vy+Vx+Vz*(Axle_spacing+Wheel_spacing);
			MOTOR_D.Target   = -Vy+Vx+Vz*(Axle_spacing+Wheel_spacing);
		
			//Wheel (motor) target speed limit //(Ŀ)ٶ޷
			MOTOR_A.Target=target_limit_float(MOTOR_A.Target,-amplitude,amplitude); 
			MOTOR_B.Target=target_limit_float(MOTOR_B.Target,-amplitude,amplitude); 
			MOTOR_C.Target=target_limit_float(MOTOR_C.Target,-amplitude,amplitude); 
			MOTOR_D.Target=target_limit_float(MOTOR_D.Target,-amplitude,amplitude); 
		} 
		
		//Omni car
		//ȫС
		else if (Car_Mode==Omni_Car) 
		{
			//Inverse kinematics //˶ѧ
			MOTOR_A.Target   =   Vy + Omni_turn_radiaus*Vz;
			MOTOR_B.Target   =  -X_PARAMETER*Vx - Y_PARAMETER*Vy + Omni_turn_radiaus*Vz;
			MOTOR_C.Target   =  +X_PARAMETER*Vx - Y_PARAMETER*Vy + Omni_turn_radiaus*Vz;
		
			//Wheel (motor) target speed limit //(Ŀ)ٶ޷
			MOTOR_A.Target=target_limit_float(MOTOR_A.Target,-amplitude,amplitude); 
			MOTOR_B.Target=target_limit_float(MOTOR_B.Target,-amplitude,amplitude); 
			MOTOR_C.Target=target_limit_float(MOTOR_C.Target,-amplitude,amplitude); 
			MOTOR_D.Target=0;	//Out of use //ûʹõ
		}
		
		//Ackermann structure car
		//С
		else if (Car_Mode==Akm_Car) 
		{
			//Ackerman car specific related variables //Сرر
			float R, Ratio=636.56, AngleR, Angle_Servo;
			
			// For Ackerman small car, Vz represents the front wheel steering Angle
			//ڰСVzǰתǶ
			AngleR=Vz;
			R=Axle_spacing/tan(AngleR)-0.5f*Wheel_spacing;
			
			// Front wheel steering Angle limit (front wheel steering Angle controlled by steering engine), unit: rad
			//ǰתǶ޷(ǰת)λrad
			AngleR=target_limit_float(AngleR,-0.49f,0.32f);
			
			//Inverse kinematics //˶ѧ
			if(AngleR!=0)
			{
				MOTOR_A.Target = Vx*(R-0.5f*Wheel_spacing)/R;
				MOTOR_B.Target = Vx*(R+0.5f*Wheel_spacing)/R;			
			}
			else 
			{
				MOTOR_A.Target = Vx;
				MOTOR_B.Target = Vx;
			}
			// The PWM value of the servo controls the steering Angle of the front wheel
			//PWMֵǰת
			Angle_Servo    =  -0.628f*pow(AngleR, 3) + 1.269f*pow(AngleR, 2) - 1.772f*AngleR + 1.573f;
			Servo=SERVO_INIT + (Angle_Servo - 1.572f)*Ratio;

			
			//Wheel (motor) target speed limit //(Ŀ)ٶ޷
			MOTOR_A.Target=target_limit_float(MOTOR_A.Target,-amplitude,amplitude); 
			MOTOR_B.Target=target_limit_float(MOTOR_B.Target,-amplitude,amplitude); 
			MOTOR_C.Target=0; //Out of use //ûʹõ
			MOTOR_D.Target=0; //Out of use //ûʹõ
			Servo=target_limit_int(Servo,800,2200);	//Servo PWM value limit //PWMֵ޷
		}
		
		//Differential car
		//С
		else if (Car_Mode==Diff_Car) 
		{
			//Inverse kinematics //˶ѧ
			float left_target = Vx - Vz * Wheel_spacing / 2.0f;  //左轮基础目标速度
			float right_target = Vx + Vz * Wheel_spacing / 2.0f; //右轮基础目标速度
			
			// 差速车速度补偿：在直行时(Vz接近0)对右轮进行补偿
			if(float_abs(Vz) < 0.1f && float_abs(Vx) > 0.05f) { // 判断为直行状态
				// 根据前进/后退方向调整补偿
				if(Vx > 0) {
					// 前进时右轮补偿
					right_target = right_target * (1.0f + Speed_Compensation_Factor);
				} else {
					// 后退时右轮补偿（方向相反）
					right_target = right_target * (1.0f + Speed_Compensation_Factor);
				}
			}
			
			MOTOR_A.Target = left_target;   //左轮目标速度
			MOTOR_B.Target = right_target;  //右轮目标速度
			
			//Wheel (motor) target speed limit //(Ŀ)ٶ޷
			MOTOR_A.Target=target_limit_float(MOTOR_A.Target,-amplitude,amplitude); 
			MOTOR_B.Target=target_limit_float(MOTOR_B.Target,-amplitude,amplitude); 
			
			// 将C和D电机设置为固定PWM值，不参与底盘驱动
			// 注意：这里直接设置Motor_Pwm而不是Target，因为不需要使用编码器反馈
			MOTOR_C.Motor_Pwm = 5040; // 30%的PWM占空比 (16799 * 0.3)
			MOTOR_D.Motor_Pwm = 8400; // 50%的PWM占空比 (16799 * 0.5)
			
			// 虽然直接设置了PWM值，但为了保持代码结构一致，仍然将Target设为0
			MOTOR_C.Target=0; 
			MOTOR_D.Target=0;
		}
		
		//FourWheel car
		//
		else if(Car_Mode==FourWheel_Car) 
		{	
			//Inverse kinematics //˶ѧ
			MOTOR_A.Target  = Vx - Vz * (Wheel_spacing +  Axle_spacing) / 2.0f; //ֵĿٶ
			MOTOR_B.Target  = Vx - Vz * (Wheel_spacing +  Axle_spacing) / 2.0f; //ֵĿٶ
			MOTOR_C.Target  = Vx + Vz * (Wheel_spacing +  Axle_spacing) / 2.0f; //ֵĿٶ
			MOTOR_D.Target  = Vx + Vz * (Wheel_spacing +  Axle_spacing) / 2.0f; //ֵĿٶ
					
			//Wheel (motor) target speed limit //(Ŀ)ٶ޷
			MOTOR_A.Target=target_limit_float( MOTOR_A.Target,-amplitude,amplitude); 
			MOTOR_B.Target=target_limit_float( MOTOR_B.Target,-amplitude,amplitude); 
			MOTOR_C.Target=target_limit_float( MOTOR_C.Target,-amplitude,amplitude); 
			MOTOR_D.Target=target_limit_float( MOTOR_D.Target,-amplitude,amplitude); 	
		}
		
		//Tank Car
		//Ĵ
		else if (Car_Mode==Tank_Car) 
		{
			//Inverse kinematics //˶ѧ
			MOTOR_A.Target  = Vx - Vz * (Wheel_spacing) / 2.0f;    //ֵĿٶ
			MOTOR_B.Target =  Vx + Vz * (Wheel_spacing) / 2.0f;    //ֵĿٶ
			
			//Wheel (motor) target speed limit //(Ŀ)ٶ޷
			MOTOR_A.Target=target_limit_float( MOTOR_A.Target,-amplitude,amplitude); 
			MOTOR_B.Target=target_limit_float( MOTOR_B.Target,-amplitude,amplitude); 
			MOTOR_C.Target=0; //Out of use //ûʹõ
			MOTOR_D.Target=0; //Out of use //ûʹõ
		}
}
/**************************************************************************
Function: FreerTOS task, core motion control task
Input   : none
Output  : none
ܣFreeRTOS񣬺˶
ڲ
ֵ  
**************************************************************************/
void Balance_task(void *pvParameters)
{ 
	  u32 lastWakeTime = getSysTickCnt();

    while(1)
    {	
			// This task runs at a frequency of 100Hz (10ms control once)
			//100HzƵУ10msһΣ
			vTaskDelayUntil(&lastWakeTime, F2T(RATE_100_HZ)); 
			
			//Time count is no longer needed after 30 seconds
			//ʱ30Ҫ
			if(Time_count<3000)Time_count++;
			
			//Get the encoder data, that is, the real time wheel speed, 
			//and convert to transposition international units
			//ȡݣʵʱٶȣתλʵλ
			Get_Velocity_Form_Encoder();   
			
			if(Check==0) //If self-check mode is not enabled //如果没有自检模式
			{
				command_lost_count++; //指令丢失计数器，CAN总线或串口数据丢失超时用于失控后1秒停止
				if(command_lost_count>RATE_100_HZ && APP_ON_Flag==0 && Remote_ON_Flag==0 && PS2_ON_Flag==0) //APP、PS2手柄、航模遥控器模式下，CAN总线或串口3数据丢失超时1秒自动进入安全模式
					Move_X=0, Move_Y=0, Move_Z=0;

				if      (APP_ON_Flag)      Get_RC();         //Handle the APP remote commands //处理APP遥控
				// else if (Remote_ON_Flag)   Remote_Control(); //Handle model aircraft remote commands //航模遥控 - 已注释避免冲突
				else if (PS2_ON_Flag)      PS2_control();    //Handle PS2 controller commands //处理PS2手柄
				
				//CAN, Usart 1, Usart 3, Uart5 control can directly get the three axis target speed, 
				//without additional processing
				//CANص13(ROS)5ֱӵõĿٶȣ⴦
				else                      Drive_Motor(Move_X, Move_Y, Move_Z);
				
				//Click the user button to update the gyroscope zero
				//ûû
				Key(); 
				
				// 更新PID参数(在需要时)
				Update_PID_Parameters();
				
				// 执行速度同步控制(差速车专用)
				Speed_Sync_Control();
				
				//If there is no abnormity in the battery voltage, and the enable switch is in the ON position,
        //and the software failure flag is 0
				//صѹسܿ״̬ʧܱ־λ״̬
				if(Turn_Off(Voltage)==0) 
				 { 			
           //Speed closed-loop control to calculate the PWM value of each motor, 
					 //PWM represents the actual wheel speed					 
					 //ٶȱջƼPWMֵPWMʵת
					 MOTOR_A.Motor_Pwm=Incremental_PI_A(MOTOR_A.Encoder, MOTOR_A.Target);
					 MOTOR_B.Motor_Pwm=Incremental_PI_B(MOTOR_B.Encoder, MOTOR_B.Target);
					 
					 // 只在非差速底盘模式下计算MOTOR_C和MOTOR_D的PWM值
					 if(Car_Mode != Diff_Car)
					 {
						 MOTOR_C.Motor_Pwm=Incremental_PI_C(MOTOR_C.Encoder, MOTOR_C.Target);
						 MOTOR_D.Motor_Pwm=Incremental_PI_D(MOTOR_D.Encoder, MOTOR_D.Target);
					 }
					 // 差速底盘模式下不使用编码器反馈，PWM值已在Drive_Motor中设置
						 
					 Limit_Pwm(16700);
					 
					 //Set different PWM control polarity according to different car models
					 //ݲͿСͺòͿPWMƼ
					 switch(Car_Mode)
					 {
							case Mec_Car:       Set_Pwm( MOTOR_A.Motor_Pwm, -MOTOR_B.Motor_Pwm, -MOTOR_C.Motor_Pwm, MOTOR_D.Motor_Pwm, 0    ); break; //Mecanum wheel car       //ķС
							case Omni_Car:      Set_Pwm(-MOTOR_A.Motor_Pwm,  MOTOR_B.Motor_Pwm, -MOTOR_C.Motor_Pwm, MOTOR_D.Motor_Pwm, 0    ); break; //Omni car                //ȫС
							case Akm_Car:       Set_Pwm( MOTOR_A.Motor_Pwm,  MOTOR_B.Motor_Pwm,  MOTOR_C.Motor_Pwm, MOTOR_D.Motor_Pwm, Servo); break; //Ackermann structure car //С
							case Diff_Car:      Set_Pwm( MOTOR_A.Motor_Pwm,  MOTOR_B.Motor_Pwm,  MOTOR_C.Motor_Pwm, MOTOR_D.Motor_Pwm, 0    ); break; //Differential car        //ֲС
							case FourWheel_Car: Set_Pwm( MOTOR_A.Motor_Pwm, -MOTOR_B.Motor_Pwm, -MOTOR_C.Motor_Pwm, MOTOR_D.Motor_Pwm, 0    ); break; //FourWheel car           // 
							case Tank_Car:      Set_Pwm( MOTOR_A.Motor_Pwm,  MOTOR_B.Motor_Pwm,  MOTOR_C.Motor_Pwm, MOTOR_D.Motor_Pwm, 0    ); break; //Tank Car                //Ĵ
					 }
				 }
				 //If Turn_Off(Voltage) returns to 1, the car is not allowed to move, and the PWM value is set to 0
				 //Turn_Off(Voltage)ֵΪ1С˶PWMֵΪ0
				 else	Set_Pwm(0,0,0,0,0); 
			 }	
		 }  
}
/**************************************************************************
Function: Assign a value to the PWM register to control wheel speed and direction
Input   : PWM
Output  : none
ܣֵPWMĴƳת뷽
ڲPWM
ֵ  
**************************************************************************/
void Set_Pwm(int motor_a,int motor_b,int motor_c,int motor_d,int servo)
{
	//Forward and reverse control of motor
	//ת
	if(motor_a<0)			PWMA1=16799,PWMA2=16799+motor_a;
	else 	            PWMA2=16799,PWMA1=16799-motor_a;
	
	//Forward and reverse control of motor
	//ת	
	if(motor_b<0)			PWMB1=16799,PWMB2=16799+motor_b;
	else 	            PWMB2=16799,PWMB1=16799-motor_b;
//  PWMB1=10000,PWMB2=5000;

	//Forward and reverse control of motor
	//ת	
	if(motor_c<0)			PWMC1=16799,PWMC2=16799+motor_c;
	else 	            PWMC2=16799,PWMC1=16799-motor_c;
	
	//Forward and reverse control of motor
	//ת
	if(motor_d<0)			PWMD1=16799,PWMD2=16799+motor_d;
	else 	            PWMD2=16799,PWMD1=16799-motor_d;
	
	//Servo control
	//
	Servo_PWM =servo;
}

/**************************************************************************
Function: Limit PWM value
Input   : Value
Output  : none
ܣPWMֵ 
ڲֵ
ֵ  
**************************************************************************/
void Limit_Pwm(int amplitude)
{	
    MOTOR_A.Motor_Pwm=target_limit_float(MOTOR_A.Motor_Pwm,-amplitude,amplitude);
    MOTOR_B.Motor_Pwm=target_limit_float(MOTOR_B.Motor_Pwm,-amplitude,amplitude);
    
    // 只在非差速底盘模式下限制MOTOR_C和MOTOR_D的PWM值
    if(Car_Mode != Diff_Car)
    {
        MOTOR_C.Motor_Pwm=target_limit_float(MOTOR_C.Motor_Pwm,-amplitude,amplitude);
        MOTOR_D.Motor_Pwm=target_limit_float(MOTOR_D.Motor_Pwm,-amplitude,amplitude);
    }
}	    
/**************************************************************************
Function: Limiting function
Input   : Value
Output  : none
ܣ޷
ڲֵ
ֵ  
**************************************************************************/
float target_limit_float(float insert,float low,float high)
{
    if (insert < low)
        return low;
    else if (insert > high)
        return high;
    else
        return insert;	
}
int target_limit_int(int insert,int low,int high)
{
    if (insert < low)
        return low;
    else if (insert > high)
        return high;
    else
        return insert;	
}
/**************************************************************************
Function: Check the battery voltage, enable switch status, software failure flag status
Input   : Voltage
Output  : Whether control is allowed, 1: not allowed, 0 allowed
صѹʹܿ״̬ʧܱ־λ״̬
ڲѹ
ֵǷƣ10allowed
**************************************************************************/
u8 Turn_Off( int voltage)
{
	    u8 temp;
			if(voltage<10||EN==0||Flag_Stop==1)
			{	                                                
				temp=1;      
				PWMA1=0;PWMA2=0;
				PWMB1=0;PWMB2=0;		
				PWMC1=0;PWMC2=0;	
				PWMD1=0;PWMD2=0;					
      }
			else
			temp=0;
			return temp;			
}
/**************************************************************************
Function: Calculate absolute value
Input   : long int
Output  : unsigned int
ܣֵ
ڲlong int
ֵunsigned int
**************************************************************************/
u32 myabs(long int a)
{ 		   
	  u32 temp;
		if(a<0)  temp=-a;  
	  else temp=a;
	  return temp;
}
/**************************************************************************
Function: Incremental PI controller
Input   : Encoder measured value (actual speed), target speed
Output  : Motor PWM
According to the incremental discrete PID formula
pwm+=Kp[ek-e(k-1)]+Ki*e(k)+Kd[e(k)-2e(k-1)+e(k-2)]
e(k) represents the current deviation
e(k-1) is the last deviation and so on
PWM stands for incremental output
In our speed control closed loop system, only PI control is used
pwm+=Kp[ek-e(k-1)]+Ki*e(k)

ܣʽPI
ڲֵ(ʵٶ)Ŀٶ
ֵPWM
ʽɢPIDʽ 
pwm+=Kp[ek-e(k-1)]+Ki*e(k)+Kd[e(k)-2e(k-1)+e(k-2)]
e(k)ƫ 
e(k-1)һεƫ  Դ 
pwm
ǵٶȿƱջϵͳ棬ֻʹPI
pwm+=Kp[ek-e(k-1)]+Ki*e(k)
**************************************************************************/
int Incremental_PI_A (float Encoder,float Target)
{ 	
	 static float Bias,Pwm,Last_bias;
	 
	 // 当目标速度为0时，重置积分项防止持续运动
	 if(Target == 0.0f) {
		 Pwm = 0.0f;
		 Last_bias = 0.0f;
		 return 0;
	 }
	 
	 Bias=Target-Encoder; //Calculate the deviation //计算偏差
	 Pwm+=Velocity_KP_L*(Bias-Last_bias)+Velocity_KI_L*Bias; 
	 if(Pwm>16700)Pwm=16700;
	 if(Pwm<-16700)Pwm=-16700;
	 Last_bias=Bias; //Save the last deviation //保存上一次偏差 
	 return Pwm;    
}
int Incremental_PI_B (float Encoder,float Target)
{  
	 static float Bias,Pwm,Last_bias;
	 
	 // 当目标速度为0时，重置积分项防止持续运动
	 if(Target == 0.0f) {
		 Pwm = 0.0f;
		 Last_bias = 0.0f;
		 return 0;
	 }
	 
	 Bias=Target-Encoder; //Calculate the deviation //计算偏差
	 Pwm+=Velocity_KP_R*(Bias-Last_bias)+Velocity_KI_R*Bias;  
	 if(Pwm>16700)Pwm=16700;
	 if(Pwm<-16700)Pwm=-16700;
	 Last_bias=Bias; //Save the last deviation //保存上一次偏差 
	 return Pwm;
}
int Incremental_PI_C (float Encoder,float Target)
{  
	 static float Bias,Pwm,Last_bias;
	 Bias=Target-Encoder; //Calculate the deviation //计算偏差
	 Pwm+=Velocity_KP*(Bias-Last_bias)+Velocity_KI*Bias; 
	 if(Pwm>16700)Pwm=16700;
	 if(Pwm<-16700)Pwm=-16700;
	 Last_bias=Bias; //Save the last deviation //保存上一次偏差 
	 return Pwm; 
}
int Incremental_PI_D (float Encoder,float Target)
{  
	 static float Bias,Pwm,Last_bias;
	 Bias=Target-Encoder; //Calculate the deviation //计算偏差
	 Pwm+=Velocity_KP*(Bias-Last_bias)+Velocity_KI*Bias;  
	 if(Pwm>16700)Pwm=16700;
	 if(Pwm<-16700)Pwm=-16700;
	 Last_bias=Bias; //Save the last deviation //保存上一次偏差 
	 return Pwm; 
}
/**************************************************************************
Function: Processes the command sent by APP through usart 2
Input   : none
Output  : none
ܣAPPͨ2͹д
ڲ
ֵ  
**************************************************************************/
void Get_RC(void)
{
	u8 Flag_Move=1;
	if(Car_Mode==Mec_Car||Car_Mode==Omni_Car) //The omnidirectional wheel moving trolley can move laterally //ȫ˶СԽкƶ
	{
	 switch(Flag_Direction)  //Handle direction control commands //
	 { 
			case 1:      Move_X=RC_Velocity;  	 Move_Y=0;             Flag_Move=1;    break;
			case 2:      Move_X=RC_Velocity;  	 Move_Y=-RC_Velocity;  Flag_Move=1; 	 break;
			case 3:      Move_X=0;      		     Move_Y=-RC_Velocity;  Flag_Move=1; 	 break;
			case 4:      Move_X=-RC_Velocity;  	 Move_Y=-RC_Velocity;  Flag_Move=1;    break;
			case 5:      Move_X=-RC_Velocity;  	 Move_Y=0;             Flag_Move=1;    break;
			case 6:      Move_X=-RC_Velocity;  	 Move_Y=RC_Velocity;   Flag_Move=1;    break;
			case 7:      Move_X=0;     	 		     Move_Y=RC_Velocity;   Flag_Move=1;    break;
			case 8:      Move_X=RC_Velocity; 	   Move_Y=RC_Velocity;   Flag_Move=1;    break; 
			default:     Move_X=0;               Move_Y=0;             Flag_Move=0;    break;
	 }
	 if(Flag_Move==0)		
	 {	
		 //If no direction control instruction is available, check the steering control status
		 //޷ָת״̬
		 if     (Flag_Left ==1)  Move_Z= PI/2*(RC_Velocity/500); //left rotation  //ת  
		 else if(Flag_Right==1)  Move_Z=-PI/2*(RC_Velocity/500); //right rotation //ת
		 else 		               Move_Z=0;                       //stop           //ֹͣ
	 }
	}	
	else //Non-omnidirectional moving trolley //ȫƶС
	{
	 switch(Flag_Direction) //Handle direction control commands //
	 { 
			case 1:      Move_X=+RC_Velocity;  	 Move_Z=0;         break;
			case 2:      Move_X=+RC_Velocity;  	 Move_Z=-PI/2;   	 break;
			case 3:      Move_X=0;      				 Move_Z=-PI/2;   	 break;	 
			case 4:      Move_X=-RC_Velocity;  	 Move_Z=-PI/2;     break;		 
			case 5:      Move_X=-RC_Velocity;  	 Move_Z=0;         break;	 
			case 6:      Move_X=-RC_Velocity;  	 Move_Z=+PI/2;     break;	 
			case 7:      Move_X=0;     	 			 	 Move_Z=+PI/2;     break;
			case 8:      Move_X=+RC_Velocity; 	 Move_Z=+PI/2;     break; 
			default:     Move_X=0;               Move_Z=0;         break;
	 }
	 if     (Flag_Left ==1)  Move_Z= PI/2; //left rotation  //ת 
	 else if(Flag_Right==1)  Move_Z=-PI/2; //right rotation //ת	
	}
	
	//Z-axis data conversion //Zת
	if(Car_Mode==Akm_Car)
	{
		//Ackermann structure car is converted to the front wheel steering Angle system target value, and kinematics analysis is pearformed
		//ṹСתΪǰתǶ
		Move_Z=Move_Z*2/9; 
	}
	else if(Car_Mode==Diff_Car||Car_Mode==Tank_Car||Car_Mode==FourWheel_Car)
	{
	  if(Move_X<0) Move_Z=-Move_Z; //The differential control principle series requires this treatment //ٿԭϵҪ˴
		Move_Z=Move_Z*RC_Velocity/500;
	}		
	
	//Unit conversion, mm/s -> m/s
  //λתmm/s -> m/s	
	Move_X=Move_X/1000;       Move_Y=Move_Y/1000;         Move_Z=Move_Z;
	
	//Control target value is obtained and kinematics analysis is performed
	//õĿֵ˶ѧ
	Drive_Motor(Move_X,Move_Y,Move_Z);
}

/**************************************************************************
Function: Handle PS2 controller control commands with enhanced deadzone detection
Input   : none
Output  : none
功能：处理PS2手柄控制命令，增强死区检测逻辑
内部使用
返回值：无
**************************************************************************/
void PS2_control(void)
{
   	int LX,LY,RY;
		int Threshold=20; //Threshold to ignore small movements of the joystick //死区阈值忽略摇杆小幅抖动
		
		// 静态变量记录上一次的摇杆活跃状态 - 用于检测从活跃状态进入死区
		static u8 LX_was_active = 0, LY_was_active = 0, RY_was_active = 0;
			
	  //128 is the median.The definition of X and Y in the PS2 coordinate system is different from that in the ROS coordinate system
	  //128为中值，PS2坐标系与ROS坐标系X、Y的定义不一样
		LY=-(PS2_LX-128);  
		LX=-(PS2_LY-128); 
		RY=-(PS2_RX-128); 
	
		// 检测当前摇杆是否在死区
		u8 LX_in_deadzone = (LX>-Threshold && LX<Threshold);
		u8 LY_in_deadzone = (LY>-Threshold && LY<Threshold);
		u8 RY_in_deadzone = (RY>-Threshold && RY<Threshold);
		
		// 检测摇杆是否从活跃状态进入死区（用于立即停止运动）
		u8 LX_entering_deadzone = (LX_was_active && LX_in_deadzone);
		u8 LY_entering_deadzone = (LY_was_active && LY_in_deadzone);
		u8 RY_entering_deadzone = (RY_was_active && RY_in_deadzone);
	
	  //Ignore small movements of the joystick //忽略摇杆小幅抖动
		if(LX_in_deadzone) LX=0; 
		if(LY_in_deadzone) LY=0; 
		if(RY_in_deadzone) RY=0; 
	
	  if (PS2_KEY==11)		RC_Velocity+=5;  //To accelerate//加速
	  else if(PS2_KEY==9)	RC_Velocity-=5;  //To slow down //减速	
	
		if(RC_Velocity<0)   RC_Velocity=0;
	
	  //Handle PS2 controller control commands
	  //处理PS2手柄控制命令
		Move_X=LX*RC_Velocity/128; 
		Move_Y=LY*RC_Velocity/128; 
	  Move_Z=RY*(PI/2)/128;      
		
		// 新增逻辑：如果摇杆从活跃状态进入死区，立即停止对应运动
		if(LX_entering_deadzone) Move_X = 0;  // 前进后退立即停止
		if(LY_entering_deadzone) Move_Y = 0;  // 左右移动立即停止（全向轮模式）
		if(RY_entering_deadzone) Move_Z = 0;  // 转向立即停止
	
	  //Z-axis data conversion //Z轴数据转换
	  if(Car_Mode==Mec_Car||Car_Mode==Omni_Car)
		{
			Move_Z=Move_Z*RC_Velocity/500;
		}	
		else if(Car_Mode==Akm_Car)
		{
			//Ackermann structure car is converted to the front wheel steering Angle system target value, and kinematics analysis is pearformed
		  //阿克曼结构小车转换为前轮转向角度系统目标值
			Move_Z=Move_Z*2/9;
		}
		else if(Car_Mode==Diff_Car||Car_Mode==Tank_Car||Car_Mode==FourWheel_Car)
		{
			if(Move_X<0) Move_Z=-Move_Z; //The differential control principle series requires this treatment //差速控制原理系列需要这样处理
			Move_Z=Move_Z*RC_Velocity/500;
		}	
		
		// 更新活跃状态记录，用于下次检测（在所有计算完成后更新）
		LX_was_active = !LX_in_deadzone;
		LY_was_active = !LY_in_deadzone;
		RY_was_active = !RY_in_deadzone;
		 
	  //Unit conversion, mm/s -> m/s
    //单位转换，mm/s -> m/s	
		Move_X=Move_X/1000;        
		Move_Y=Move_Y/1000;    
		Move_Z=Move_Z;
		
		//Control target value is obtained and kinematics analysis is performed
	  //获得控制目标值并进行运动学解算
		Drive_Motor(Move_X,Move_Y,Move_Z);		 			
}

/**************************************************************************
Function: The remote control command of model aircraft is processed
Input   : none
Output  : none
ܣԺģңؿд
ڲ
ֵ  
**************************************************************************/
void Remote_Control(void)
{
	  //Data within 1 second after entering the model control mode will not be processed
	  //Խ뺽ģģʽ1ڵݲ
    static u8 thrice=100; 
    int Threshold=100; //Threshold to ignore small movements of the joystick //ֵҡСȶ

	  //limiter //޷
    int LX,LY,RY,RX,Remote_RCvelocity; 
		Remoter_Ch1=target_limit_int(Remoter_Ch1,1000,2000);
		Remoter_Ch2=target_limit_int(Remoter_Ch2,1000,2000);
		Remoter_Ch3=target_limit_int(Remoter_Ch3,1000,2000);
		Remoter_Ch4=target_limit_int(Remoter_Ch4,1000,2000);

	  // Front and back direction of left rocker. Control forward and backward.
	  //ҡǰ򡣿ǰˡ
    LX=Remoter_Ch2-1500; 
	
	  //Left joystick left and right.Control left and right movement. Only the wheelie omnidirectional wheelie will use the channel.
	  //Ackerman trolleys use this channel as a PWM output to control the steering gear
	  //ҡҷ򡣿ƶȫֲŻʹõͨСʹøͨ΢PWMƶ
    LY=Remoter_Ch4-1500;

    //Front and back direction of right rocker. Throttle/acceleration/deceleration.
		//ҡǰ/Ӽ١
	  RX=Remoter_Ch3-1500;

    //Right stick left and right. To control the rotation. 
		//ҡҷ򡣿ת
    RY=Remoter_Ch1-1500; 

    if(LX>-Threshold&&LX<Threshold)LX=0;
    if(LY>-Threshold&&LY<Threshold)LY=0;
    if(RX>-Threshold&&RX<Threshold)RX=0;
	  if(RY>-Threshold&&RY<Threshold)RY=0;
		
		//Throttle related //
		Remote_RCvelocity=RC_Velocity+RX;
	  if(Remote_RCvelocity<0)Remote_RCvelocity=0;
		
		//The remote control command of model aircraft is processed
		//Ժģңؿд
    Move_X= LX*Remote_RCvelocity/500; 
		Move_Y=-LY*Remote_RCvelocity/500;
		Move_Z=-RY*(PI/2)/500;      
			 
		//Zת
	  if(Car_Mode==Mec_Car||Car_Mode==Omni_Car)
		{
			Move_Z=Move_Z*Remote_RCvelocity/500;
		}	
		else if(Car_Mode==Akm_Car)
		{
			//Ackermann structure car is converted to the front wheel steering Angle system target value, and kinematics analysis is pearformed
		  //ṹСתΪǰתǶ
			Move_Z=Move_Z*2/9;
		}
		else if(Car_Mode==Diff_Car||Car_Mode==Tank_Car||Car_Mode==FourWheel_Car)
		{
			if(Move_X<0) Move_Z=-Move_Z; //The differential control principle series requires this treatment //ٿԭϵҪ˴
			Move_Z=Move_Z*Remote_RCvelocity/500;
		}
		
	  //Unit conversion, mm/s -> m/s
    //λתmm/s -> m/s	
		Move_X=Move_X/1000;       
    Move_Y=Move_Y/1000;      
		Move_Z=Move_Z;
		
	  //Data within 1 second after entering the model control mode will not be processed
	  //Խ뺽ģģʽ1ڵݲ
    if(thrice>0) Move_X=0,Move_Z=0,thrice--;
				
		//Control target value is obtained and kinematics analysis is performed
	  //õĿֵ˶ѧ
		Drive_Motor(Move_X,Move_Y,Move_Z);
}
/**************************************************************************
Function: Click the user button to update gyroscope zero
Input   : none
Output  : none
ûû
ڲ
ֵ  
**************************************************************************/
void Key(void)
{	
	u8 tmp;
	tmp=click_N_Double_MPU6050(50); 
	if(tmp==2)memcpy(Deviation_gyro,Original_gyro,sizeof(gyro)),memcpy(Deviation_accel,Original_accel,sizeof(accel));
}
/**************************************************************************
Function: Read the encoder value and calculate the wheel speed, unit m/s
Input   : none
Output  : none
ȡֵ㳵ٶȣλm/s
ڲ
ֵ  
**************************************************************************/
void Get_Velocity_Form_Encoder(void)
{
	  //Retrieves the original data of the encoder
	  //ȡԭʼ
		float Encoder_A_pr,Encoder_B_pr,Encoder_C_pr,Encoder_D_pr; 
		OriginalEncoder.A=Read_Encoder(2);	
		OriginalEncoder.B=Read_Encoder(3);	
		OriginalEncoder.C=Read_Encoder(4);	
		OriginalEncoder.D=Read_Encoder(5);	

	//test_num=OriginalEncoder.B;
	
	  //Decide the encoder numerical polarity according to different car models
		//ݲͿСͺžֵ
		switch(Car_Mode)
		{
			case Mec_Car:       Encoder_A_pr= OriginalEncoder.A; Encoder_B_pr= OriginalEncoder.B; Encoder_C_pr=-OriginalEncoder.C;  Encoder_D_pr=-OriginalEncoder.D; break; 
			case Omni_Car:      Encoder_A_pr=-OriginalEncoder.A; Encoder_B_pr=-OriginalEncoder.B; Encoder_C_pr=-OriginalEncoder.C;  Encoder_D_pr=-OriginalEncoder.D; break;
			case Akm_Car:       Encoder_A_pr= OriginalEncoder.A; Encoder_B_pr=-OriginalEncoder.B; Encoder_C_pr= OriginalEncoder.C;  Encoder_D_pr= OriginalEncoder.D; break;
			case Diff_Car:      Encoder_A_pr= OriginalEncoder.A; Encoder_B_pr=-OriginalEncoder.B; Encoder_C_pr= OriginalEncoder.C;  Encoder_D_pr= OriginalEncoder.D; break;
			case FourWheel_Car: Encoder_A_pr= OriginalEncoder.A; Encoder_B_pr= OriginalEncoder.B; Encoder_C_pr=-OriginalEncoder.C;  Encoder_D_pr=-OriginalEncoder.D; break; 
			case Tank_Car:      Encoder_A_pr= OriginalEncoder.A; Encoder_B_pr=-OriginalEncoder.B; Encoder_C_pr= OriginalEncoder.C;  Encoder_D_pr= OriginalEncoder.D; break; 
		}
		
		//The encoder converts the raw data to wheel speed in m/s
		//ԭʼתΪٶȣλm/s
		MOTOR_A.Encoder= Encoder_A_pr*CONTROL_FREQUENCY*Wheel_perimeter/Encoder_precision;  
		MOTOR_B.Encoder= Encoder_B_pr*CONTROL_FREQUENCY*Wheel_perimeter/Encoder_precision;  
		MOTOR_C.Encoder= Encoder_C_pr*CONTROL_FREQUENCY*Wheel_perimeter/Encoder_precision; 
		MOTOR_D.Encoder= Encoder_D_pr*CONTROL_FREQUENCY*Wheel_perimeter/Encoder_precision; 
}
/**************************************************************************
Function: Smoothing the three axis target velocity
Input   : Three-axis target velocity
Output  : none
ܣĿٶƽ
ڲĿٶ
ֵ  
**************************************************************************/
void Smooth_control(float vx,float vy,float vz)
{
	float step=0.01;

	if	   (vx>0) 	smooth_control.VX+=step;
	else if(vx<0)		smooth_control.VX-=step;
	else if(vx==0)	smooth_control.VX=smooth_control.VX*0.9f;
	
	if	   (vy>0)   smooth_control.VY+=step;
	else if(vy<0)		smooth_control.VY-=step;
	else if(vy==0)	smooth_control.VY=smooth_control.VY*0.9f;
	
	if	   (vz>0) 	smooth_control.VZ+=step;
	else if(vz<0)		smooth_control.VZ-=step;
	else if(vz==0)	smooth_control.VZ=smooth_control.VZ*0.9f;
	
	smooth_control.VX=target_limit_float(smooth_control.VX,-float_abs(vx),float_abs(vx));
	smooth_control.VY=target_limit_float(smooth_control.VY,-float_abs(vy),float_abs(vy));
	smooth_control.VZ=target_limit_float(smooth_control.VZ,-float_abs(vz),float_abs(vz));
}
/**************************************************************************
Function: Floating-point data calculates the absolute value
Input   : float
Output  : The absolute value of the input number
ܣݼֵ
ڲ
ֵľֵ
**************************************************************************/
float float_abs(float insert)
{
	if(insert>=0) return insert;
	else return -insert;
}
/**************************************************************************
Function: Prevent the potentiometer to choose the wrong mode, resulting in initialization error caused by the motor spinning.Out of service
Input   : none
Output  : none
ܣֹλѡģʽ³ʼתֹͣʹ
ڲ
ֵ  
**************************************************************************/
void robot_mode_check(void)
{
	static u8 error=0;

	if(abs(MOTOR_A.Motor_Pwm)>2500||abs(MOTOR_B.Motor_Pwm)>2500||abs(MOTOR_C.Motor_Pwm)>2500||abs(MOTOR_D.Motor_Pwm)>2500)   error++;
	//If the output is close to full amplitude for 6 times in a row, it is judged that the motor rotates wildly and makes the motor incapacitated
	//жΪ6νӽжΪתõʧ	
	if(error>6) EN=0,Flag_Stop=1,robot_mode_check_flag=1;  
}

/**************************************************************************
Function: Speed synchronization control for differential car
Input   : none
Output  : none
功能：差速车速度同步控制
内部使用
返回值：无
**************************************************************************/
void Speed_Sync_Control(void)
{
	static float speed_error_accumulate = 0.0f;
	static int sync_control_count = 0;
	
	// 只在差速车模式下工作
	if(Car_Mode != Diff_Car) return;
	
	// 计算左右轮速度差异
	float speed_diff = MOTOR_A.Encoder - MOTOR_B.Encoder;  // 左轮速度 - 右轮速度
	float speed_avg = (MOTOR_A.Encoder + MOTOR_B.Encoder) / 2.0f;
	
	// 在直行状态下进行速度同步控制
	if(float_abs(Move_Z) < 0.1f && float_abs(speed_avg) > 0.05f) {
		speed_error_accumulate += speed_diff;
		sync_control_count++;
		
		// 每50个控制周期(0.5秒)调整一次补偿系数
		if(sync_control_count >= 50) {
			// 如果左轮普遍比右轮快，增加右轮补偿
			if(speed_error_accumulate > 0.05f) {
				Speed_Compensation_Factor += 0.001f;  // 小幅增加补偿
			}
			// 如果右轮普遍比左轮快，减少右轮补偿
			else if(speed_error_accumulate < -0.05f) {
				Speed_Compensation_Factor -= 0.001f;  // 小幅减少补偿
			}
			
			// 限制补偿系数范围
			if(Speed_Compensation_Factor > 0.1f) Speed_Compensation_Factor = 0.1f;
			if(Speed_Compensation_Factor < -0.1f) Speed_Compensation_Factor = -0.1f;
			
			// 重置计数器和累积误差
			speed_error_accumulate = 0.0f;
			sync_control_count = 0;
		}
	} else {
		// 非直行状态时重置计数器
		speed_error_accumulate = 0.0f;
		sync_control_count = 0;
	}
}

/**************************************************************************
Function: Update PID parameters for left and right wheels
Input   : none
Output  : none
功能：更新左右轮PID参数
内部使用
返回值：无
**************************************************************************/
void Update_PID_Parameters(void)
{
	// 可以通过串口或其他方式接收新的PID参数
	// 这里提供一个基础的参数更新框架
	
	// 如果需要，可以为左右轮设置不同的PID参数
	// 例如：右轮可能需要稍微不同的参数来补偿机械差异
	Velocity_KP_L = Velocity_KP;      // 左轮使用基础参数
	Velocity_KI_L = Velocity_KI;
	
	Velocity_KP_R = Velocity_KP;      // 右轮可以有微调
	Velocity_KI_R = Velocity_KI;
}

/**************************************************************************
Function: Manually adjust speed compensation factor
Input   : compensation value
Output  : none
功能：手动调整速度补偿系数
内部使用
返回值：无
**************************************************************************/
void Speed_Compensation_Adjust(float compensation)
{
	Speed_Compensation_Factor = compensation;
	
	// 限制补偿系数范围
	if(Speed_Compensation_Factor > 0.2f) Speed_Compensation_Factor = 0.2f;
	if(Speed_Compensation_Factor < -0.2f) Speed_Compensation_Factor = -0.2f;
}