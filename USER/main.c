/***********************************************
��˾����Ȥ�Ƽ�����ݸ�����޹�˾
Ʒ�ƣ�WHEELTEC
������wheeltec.net
�Ա����̣�shop114407458.taobao.com 
����ͨ: https://minibalance.aliexpress.com/store/4455017
�汾��V5.0
�޸�ʱ�䣺2022-05-05

Brand: WHEELTEC
Website: wheeltec.net
Taobao shop: shop114407458.taobao.com 
Aliexpress: https://minibalance.aliexpress.com/store/4455017
Version: V5.0
Update��2022-05-05

All rights reserved
***********************************************/
#include "system.h"
#include "LED.H"

//Task priority    //ȼ
#define START_TASK_PRIO	1

//Task stack size //ջС	
#define START_STK_SIZE 	256  

//Task handle     //
TaskHandle_t StartTask_Handler;

//Task function   //
void start_task(void *pvParameters);

//Main function //������
int main(void)
{
	// Initialize the system, configure system settings
	//初始化系统，配置系统各项设置
	systemInit();
	
	// 系统初始化后适当延时，确保硬件稳定
	delay_ms(300);
	
	// 确保BLDC电机处于停止状态
	BLDC_Stop_All_Motors();
	
	// 输出状态指示
	LED = 0;  // 点亮LED表示系统初始化完成
	delay_ms(200);
	LED = 1;
	
	// Create the start task from the task pool; task name, task function, task priority, etc
	//从任务池创建任务；任务名称，任务函数，任务优先级等
	xTaskCreate((TaskFunction_t )start_task,            //Task function   //任务函数
							(const char*    )"start_task",          //Task name       //任务名称
							(uint16_t       )START_STK_SIZE,        //Task stack size //任务堆栈大小
							(void*          )NULL,                  //Arguments passed to the task function //传递给任务函数的参数
							(UBaseType_t    )START_TASK_PRIO,       //Task priority   //任务优先级
							(TaskHandle_t*  )&StartTask_Handler);   //Task handle     //任务句柄    					
	vTaskStartScheduler();  //Enables task scheduling //启动任务调度器	
	
	return 0;
}
 
//Start task task function //ʼ
void start_task(void *pvParameters)
{
    taskENTER_CRITICAL(); //Enter the critical area //ٽ
	
    //Create the task //
   	xTaskCreate(Balance_task,  "Balance_task",  BALANCE_STK_SIZE,  NULL, BALANCE_TASK_PRIO,  NULL);	//Vehicle motion control task //С˶
	  xTaskCreate(MPU6050_task, "MPU6050_task", MPU6050_STK_SIZE, NULL, MPU6050_TASK_PRIO, NULL);	//IMU data read task //IMUݶȡ 
    xTaskCreate(show_task,     "show_task",     SHOW_STK_SIZE,     NULL, SHOW_TASK_PRIO,     NULL); //The OLED display displays tasks //OLEDʾʾ
    xTaskCreate(led_task,      "led_task",      LED_STK_SIZE,      NULL, LED_TASK_PRIO,      NULL);	//LED light flashing task //LED˸
    xTaskCreate(pstwo_task,    "PSTWO_task",    PS2_STK_SIZE,      NULL, PS2_TASK_PRIO,      NULL);	//Read the PS2 controller task //ȡPS2ֱ
    xTaskCreate(data_task,     "DATA_task",     DATA_STK_SIZE,     NULL, DATA_TASK_PRIO,     NULL);	//Usartx3, Usartx1 and CAN send data task //31CAN
	
    vTaskDelete(StartTask_Handler); //Delete the start task //ɾʼ

    taskEXIT_CRITICAL();            //Exit the critical section//˳ٽ
}






