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
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/*2ms周期任务配置*/
#define TASK_2MS_STACK_DEPTH 256
#define TASK_2MS_PRIORITY 2
TaskHandle_t Task_2ms_Handle;
void App_Task_2MS(void *pvParameters);

/*4ms周期任务配置*/
#define TASK_4MS_STACK_DEPTH 256
#define TASK_4MS_PRIORITY 2
TaskHandle_t Task_4ms_Handle;
void App_Task_4MS(void *pvParameters);


/*50ms周期任务配置*/
#define TASK_50MS_STACK_DEPTH 256
#define TASK_250S_PRIORITY 2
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
   if(HAL_OK!=Int_MPU6050_Init());
   {
    
   }
   if(HAL_OK!=NRF24L01_Init())
   {


   }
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
  /* Infinite loop */
  /*测试电源管理*/
  //  HAL_ADC_Start_DMA(&hadc1,(uint32_t* )ADC_Value, 8);//这里数组必须预留一定位置不然程序将会卡死（bug)

   /*测试LED灯控*/
  //  LED.status=WARNING;



  // /*测试NRF24L01通信*/
  // NRF24L01_RX_Mode();
  // uint8_t rx_buf[28]={0};
  // NRF24L01_Check();
  // /*初始化内外环的PID参数*/
  // App_PID_Param_Init();
  for(;;)
  {

    /*======测试读取电压====*/
    // HAL_ADC_GetValue();//不使用DMA时
    // bat_val=ADC_Value[0]*3.3/4095*2;
    // printf("电池电压:%1.f",bat_val);
    // APP_FLIGHT_Vol_Check();//电压检测


    /*=========测试LED==========*/
    // LED_Toggle(LED1_GPIO_Port,LED1_Pin);
    // LED_Toggle(LED2_GPIO_Port,LED2_Pin);
    // LED_Toggle(LED3_GPIO_Port,LED3_Pin);
    // LED_Toggle(LED4_GPIO_Port,LED4_Pin);
    /*========测试灯控状态=========*/
    
    // App_Flight_PilotLED();

    /*==========测试MPU6050数据处理=========*/
    // App_Flight_MPU_Data();
    //此处应添加打印

    // /*======测试IMU======*/
    // App_Flight_MPU_Data();//获取数据
    // gyroAccel.accel.x=MPU6050.ax;
    // gyroAccel.accel.y=MPU6050.ay;
    // gyroAccel.accel.z=MPU6050.az;
    // gyroAccel.gyro.x=MPU6050.gx;
    // gyroAccel.gyro.y=MPU6050.gy;
    // gyroAccel.gyro.z=MPU6050.gz;
    // Common_IMU_GetEulerAngle(&gyroAccel,&eulerAngle, 0.006f);
    // printf("pitch=%.1f\r\n",eulerAngle.pitch);
    // printf("roll=%.1f\r\n",eulerAngle.roll);
    // printf("yaw=%1.f\r\n",eulerAngle.yaw);

    // /*=======测试NRF24L01通信========*/

    // NRF24L01_RxPacket(rx_buf);
    // App_Flight_Remote_Check(rx_buf,28);
    // App_Flight_RC_Analysis();
    // HAL_Delay(6);

  }
  /* USER CODE END StartDefaultTask */
}

/* Private application code --------------------------------------------------*/
/* USER CODE BEGIN Application */

/* USER CODE END Application */

