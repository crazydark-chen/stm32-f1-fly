/*
 * @Author: error: error: git config user.name & please set dead value or install git && error: git config user.email & please set dead value or install git & please set dead value or install git
 * @Date: 2025-11-08 15:42:11
 * @LastEditors: error: error: git config user.name & please set dead value or install git && error: git config user.email & please set dead value or install git & please set dead value or install git
 * @LastEditTime: 2025-11-30 22:55:40
 * @FilePath: \MDK-ARMd:\keilproject\stm32project\stm32-f1-fly\FLCL\FLCL.h
 * @Description: 
 * 
 * Copyright (c) 2025 by ${git_name_email}, All Rights Reserved. 
 */
#ifndef _FICL_H
#define _FICL_H

#include "main.h"
#include "Common_PID.h"

#define ENMERGENCY_0 0//这个阶段表示发生紧急状况
#define WAITING_1 1 //这个阶段判断油门是否最低，如果是，变成第二阶段
#define WAITING_2 2 //这个阶段判断油门是否最高，如果是，变成第三阶段
#define WAITING_3 3 //这个阶段判断油门是否最低，如果是，变成第四阶段
#define WAITING_4 4 //这个阶段表示解锁成功
#define PROCESS   5 //正式进入操作
#define EXIT      6 //紧急推出

#define LIMIT(x,z) do { if ((x) > (z)) (x) = (z); } while(0)

typedef enum{UNLOCK,LOCK} UNLOCK_FLAG;



/**
 * @brief 遥控器数据结构
 */
typedef struct 
{
    int16_t THR; // 油门通道
    int16_t YAW; // 偏航通道
    int16_t ROL; // 横滚通道
    int16_t PIT; // 俯仰通道
    int16_t AUX1; // 辅助通道1
    int16_t AUX2; // 辅助通道2
    int16_t AUX3; // 辅助通道3
    int16_t AUX4; // 辅助通道4
    int16_t AUX5; // 辅助通道5
    int16_t AUX6; // 辅助通道6
}_STRemote;

typedef struct
{
    uint16_t FlashTime;
    enum
    {
        AlwaysOn,//常亮
        AlwaysOff,//常暗
        AllFlashLight,//所有都闪烁
        AlternateFlash,//交替闪烁
        WARNING,//告警
        DANGEROUS,//危险
        GET_OFFSET
    }status; 
}SLED;

// MPU6050数据结构体
typedef struct {
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;
} _STMPU;


/*在头文件中extern,方便别人引用*/

extern uint16_t ADC_Value[8];

extern SLED LED;
extern _STMPU MPU6050;
extern _STRemote remote;

extern Single_PID_Handle_t PIDPitch;
extern Single_PID_Handle_t PIDRoll;
extern Single_PID_Handle_t PIDYaw;
extern Single_PID_Handle_t PIDRateX;
extern Single_PID_Handle_t PIDRateY;
extern Single_PID_Handle_t PIDRateZ;//PID结构体句柄


void App_Flight_PilotLED(void);
void APP_FLIGHT_Vol_Check(void);
void App_Flight_MPU_Data(void);
void App_Flight_Remote_Check(uint8_t *buf,uint8_t len);
void App_Flight_RC_Unlock(void);
void App_Flight_RC_Analysis(void);

void App_Flight_PID_Control(void);

void App_Flight_Motor_Control(void);

void App_PID_Param_Init(void);

#endif
