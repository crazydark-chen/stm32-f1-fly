#ifndef __COMMON_PID_H__
#define __COMMON_PID_H__
#include <stdint.h>

typedef struct
{
    float kp;
    float ki;
    float kd;
    float target;
    float measure;
    float sum;
    float last_error;
    float dt;
    float out;
} Single_PID_Handle_t;

void Common_Single_PID(Single_PID_Handle_t *pid_handle);

void Common_Serial_PID(Single_PID_Handle_t *outter_pid, Single_PID_Handle_t *inner_pid);

void Reset_PID(Single_PID_Handle_t**pidobeject,uint8_t len);

#endif /* __COMMON_PID_H__ */
