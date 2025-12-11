/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * File Name          : freertos.c
  * Description        : Code for freertos applications
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2025 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "FreeRTOS.h"
#include "task.h"
#include "main.h"
#include "cmsis_os.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "stdio.h"
#include "FLCL.h"
#include "LED.h"
#include "Int_MPU6050.h"
#include "Common_IMU.h"
#include "NRF2401.h"
#include "adc.h"
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */


/*2ms周期任务配置*/
#define TASK_2MS_STACK_DEPTH 256
#define TASK_2MS_PRIORITY 4
TaskHandle_t Task_2ms_Handle;
void App_Task_2MS(void *pvParameters);

/*4ms周期任务配置*/
#define TASK_4MS_STACK_DEPTH 256
#define TASK_4MS_PRIORITY 3
TaskHandle_t Task_4ms_Handle;
void App_Task_4MS(void *pvParameters);


/*50ms周期任务配置*/
#define TASK_50MS_STACK_DEPTH 256
#define TASK_50MS_PRIORITY 2
TaskHandle_t Task_50ms_Handle;
void App_Task_50MS(void *pvParameters);

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN Variables */


// uint16_t ADC_Value[8];
// extern ADC_HandleTypeDef hadc1;

/* USER CODE END Variables */
/* Definitions for defaultTask */
osThreadId_t defaultTaskHandle;
const osThreadAttr_t defaultTask_attributes = {
  .name = "defaultTask",
  .stack_size = 128 * 4,
  .priority = (osPriority_t) osPriorityNormal,
};

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN FunctionPrototypes */

/* USER CODE END FunctionPrototypes */

void StartDefaultTask(void *argument);

void MX_FREERTOS_Init(void); /* (MISRA C 2004 rule 8.1) */

/**
  * @brief  FreeRTOS initialization
  * @param  None
  * @retval None
  */
void MX_FREERTOS_Init(void) {
  /* USER CODE BEGIN Init */
  App_PID_Param_Init();
  NRF24L01_Init();
  NRF24L01_RX_Mode();
  Int_MPU6050_Init();
  HAL_ADC_Start_DMA(&hadc1,(uint32_t* )ADC_Value, 8);//这里数组必须预留一定位置不然程序将会卡死（bug)
  /* USER CODE END Init */

  /* USER CODE BEGIN RTOS_MUTEX */
  /* add mutexes, ... */
  /* USER CODE END RTOS_MUTEX */

  /* USER CODE BEGIN RTOS_SEMAPHORES */
  /* add semaphores, ... */
  /* USER CODE END RTOS_SEMAPHORES */
  
  /* USER CODE BEGIN RTOS_TIMERS */
  /* start timers, add new ones, ... */
  /* USER CODE END RTOS_TIMERS */

  /* USER CODE BEGIN RTOS_QUEUES */
  /* add queues, ... */
  /* USER CODE END RTOS_QUEUES */

  /* Create the thread(s) */
  /* creation of defaultTask */
  defaultTaskHandle = osThreadNew(StartDefaultTask, NULL, &defaultTask_attributes);

  /* USER CODE BEGIN RTOS_THREADS */
  /* add threads, ... */
  /* USER CODE END RTOS_THREADS */

  /* USER CODE BEGIN RTOS_EVENTS */
  /* add events, ... */
  /* USER CODE END RTOS_EVENTS */

}

/* USER CODE BEGIN Header_StartDefaultTask */
/**
  * @brief  Function implementing the defaultTask thread.
  * @param  argument: Not used
  * @retval None
  */
/* USER CODE END Header_StartDefaultTask */
void StartDefaultTask(void *argument)
{
  /* USER CODE BEGIN StartDefaultTask */

  taskENTER_CRITICAL();
  
  // 创建2ms周期任务
  xTaskCreate((TaskFunction_t)App_Task_2MS,(char *)"Task_2ms",(configSTACK_DEPTH_TYPE)TASK_2MS_STACK_DEPTH,(void *)NULL,(UBaseType_t)TASK_2MS_PRIORITY,(TaskHandle_t*)&Task_2ms_Handle);
  
  // 创建4ms周期任务
  xTaskCreate((TaskFunction_t)App_Task_4MS,(char *)"Task_4ms",(configSTACK_DEPTH_TYPE)TASK_4MS_STACK_DEPTH,(void *)NULL,(UBaseType_t)TASK_4MS_PRIORITY,(TaskHandle_t*)&Task_4ms_Handle);
  
  // 创建50ms周期任务
  xTaskCreate((TaskFunction_t)App_Task_50MS,(char *)"Task_50ms",(configSTACK_DEPTH_TYPE)TASK_50MS_STACK_DEPTH,(void *)NULL,(UBaseType_t)TASK_50MS_PRIORITY,(TaskHandle_t*)&Task_50ms_Handle);

  vTaskDelete(NULL);
  taskEXIT_CRITICAL();
  
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/**
 * @description: 读取处理好的MPU6050数据，完成PID控制
 * @param {void} *argument
 * @return {*}
 */
void App_Task_2MS(void *argument)
{
  TickType_t pxPreviousWakeTime;
  pxPreviousWakeTime=xTaskGetTickCount();
  while(1)
  {
    /*获取MPU6050六轴数据*/
    App_Flight_MPU_Data();
    gyroAccel.accel.x=MPU6050.ax;
    gyroAccel.accel.y=MPU6050.ay;
    gyroAccel.accel.z=MPU6050.az;
    gyroAccel.gyro.x=MPU6050.gx;
    gyroAccel.gyro.y=MPU6050.gy;
    gyroAccel.gyro.z=MPU6050.gz;
    /*计算欧拉角，注意第二个参数需要等于调用周期*/
    Common_IMU_GetEulerAngle(&gyroAccel,&eulerAngle,0.002f);
    /*三个串级PID计算*/
    App_Flight_PID_Control();//判断是否解锁后完成pid计算
    App_Flight_Motor_Control();//刷新电机重装载值
    vTaskDelayUntil(&pxPreviousWakeTime,2);//延迟2个系统时
  }
}


/**
 * @description: 遥控器数据接收解析任务
 * @param {void} *argument
 * @return {*}
 */
void App_Task_4MS(void *argument)
{
  TickType_t pxPreviousWakeTime;
  pxPreviousWakeTime=xTaskGetTickCount();
  while(1)
  {
    /*2.4G接收数据，注意调用周期<=发送周期*/
    NRF24L01_RxPacket(rx_buff);//读数据
    /*解析要控制数据，进行校验*/
    App_Flight_Remote_Check(rx_buff,TX_PLOAD_WIDTH);//解析收到的数据
    /*遥控器指令的处理，解锁、失联*/
    App_Flight_RC_Analysis();//分析数据代表的具体指令
    vTaskDelayUntil(&pxPreviousWakeTime,4);//延迟4个系统时
  }
}

/**
 * @description: 根据无人机当前的操控状态，执行LED灯控制
 * @param {void} *argument
 * @return {*}
 */
void App_Task_50MS(void *argument)
{
  TickType_t pxPreviousWakeTime;
  pxPreviousWakeTime=xTaskGetTickCount();
  while(1)
  {
    /*灯控处理*/
    App_Flight_PilotLED();
    vTaskDelayUntil(&pxPreviousWakeTime,50);//延迟50个系统时
  }
}
/* USER CODE END Application */
