/*
 * @Author: error: error: git config user.name & please set dead value or install git && error: git config user.email & please set dead value or install git & please set dead value or install git
 * @Date: 2025-11-08 22:56:28
 * @LastEditors: error: error: git config user.name & please set dead value or install git && error: git config user.email & please set dead value or install git & please set dead value or install git
 * @LastEditTime: 2025-12-02 20:59:10
 * @FilePath: \MDK-ARMd:\keilproject\stm32project\stm32-f1-fly\COM\Common_IMU.h
 * @Description: 
 * 
 * Copyright (c) 2025 by ${git_name_email}, All Rights Reserved. 
 */
#ifndef __COMMON_IMU_H
#define __COMMON_IMU_H

#include "math.h"
#include "Common_Types.h"

/* 表示四元数的结构体 */
typedef struct
{
    float q0;
    float q1;
    float q2;
    float q3;
} Quaternion_Struct;

extern float RtA;
extern float Gyro_G;
extern float Gyro_Gr;
extern A_G_Struct_t gyroAccel;
extern EulerAngle_Struct eulerAngle;

void Common_IMU_GetEulerAngle(A_G_Struct_t *gyroAccel,
                              EulerAngle_Struct *eulerAngle,
                              float dt);
float Common_IMU_GetNormAccZ(void);

#endif
