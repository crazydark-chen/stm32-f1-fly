#include "Common_PID.h"

void Common_Single_PID(Single_PID_Handle_t *pid_handle)
{
    /*1、计算偏差值*/
    float current_error = pid_handle->target - pid_handle->measure;
    /*2、计算每一项*/
    /*2.1比例项*/
    float p_part = pid_handle->kp * current_error;
    /*2.2积分项*/
    pid_handle->sum += current_error * pid_handle->dt;
    float i_part = pid_handle->ki * pid_handle->sum;
    /*2.3微分项*/
    float d_part = pid_handle->kd * (current_error - pid_handle->last_error) / pid_handle->dt;
    /*3、计算输出*/
    pid_handle->out = p_part + i_part + d_part;
    /*4、保存本次误差给下次计算使用*/
    pid_handle->last_error = current_error;
}

void Common_Serial_PID(Single_PID_Handle_t *outter_pid, Single_PID_Handle_t *inner_pid)
{
    // 先算外环PID 产生输出值
    Common_Single_PID(outter_pid);
    inner_pid->target = outter_pid->out;
    Common_Single_PID(inner_pid);
}


void Reset_PID(Single_PID_Handle_t**pidobeject,uint8_t len)
{
    for(int i=0;i<len;i++)
    {
        (*(pidobeject+i))->target=0;
        (*(pidobeject+i))->sum=0;
        (*(pidobeject+i))->out=0;
        (*(pidobeject+i))->last_error=0;
    }
}
