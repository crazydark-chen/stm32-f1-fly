#include "FLCL.h"
#include "stdio.h"
#include "LED.h"
#include "Int_MPU6050.h"
#include "Common_Filter.h"
#include "NRF2401.h"
#include "Common_PID.h"
#include "Common_IMU.h"
#include "tim.h"

uint16_t ADC_Value[8];

Single_PID_Handle_t PIDPitch;
Single_PID_Handle_t PIDRoll;
Single_PID_Handle_t PIDYaw;
Single_PID_Handle_t PIDRateX;
Single_PID_Handle_t PIDRateY;
Single_PID_Handle_t PIDRateZ;//PID结构体句柄

Single_PID_Handle_t *PID_ALL[]={&PIDPitch,&PIDRoll,&PIDYaw,&PIDRateX,&PIDRateY,&PIDRateZ};

float bat_val;

SLED LED = {1000, AlwaysOff};
uint16_t LED_count = 0;
ACCEL_t accel;
GYRO_t gyro;
_STMPU MPU6050;
_STRemote remote;
UNLOCK_FLAG rc_unlock_flag = LOCK;

/*四个电机的重装值*/
int16_t motor1=0;//右后
int16_t motor2=0;//右前
int16_t motor3=0;//左前
int16_t motor4=0;//左后



void App_Flight_PilotLED(void)
{
    /*1、判断FlashTime*/
    static uint16_t lastTime = 0;
    uint16_t nowTime = HAL_GetTick();

    if (nowTime - lastTime > LED.FlashTime)
    {
        /*记录上次重置灯状态的时间并将灯跳到默认状态*/
        lastTime = nowTime;
        LED.status = AlwaysOff;
    }

    switch (LED.status)
    {
    case AlwaysOn:
        LED_ON(LED1_GPIO_Port, LED1_Pin);
        LED_ON(LED2_GPIO_Port, LED2_Pin);
        LED_ON(LED3_GPIO_Port, LED3_Pin);
        LED_ON(LED4_GPIO_Port, LED4_Pin);
        break;

    case AlwaysOff:
        LED_OFF(LED1_GPIO_Port, LED1_Pin);
        LED_OFF(LED2_GPIO_Port, LED2_Pin);
        LED_OFF(LED3_GPIO_Port, LED3_Pin);
        LED_OFF(LED4_GPIO_Port, LED4_Pin);
        break;

    case AllFlashLight:
        LED_Toggle(LED1_GPIO_Port, LED1_Pin);
        LED_Toggle(LED2_GPIO_Port, LED2_Pin);
        LED_Toggle(LED3_GPIO_Port, LED3_Pin);
        LED_Toggle(LED4_GPIO_Port, LED4_Pin);
        break;

    case AlternateFlash:
        /*前后交替闪烁，先设置初始状态*/
        LED_ON(LED1_GPIO_Port, LED1_Pin);
        LED_ON(LED2_GPIO_Port, LED2_Pin);
        LED_OFF(LED3_GPIO_Port, LED3_Pin);
        LED_OFF(LED4_GPIO_Port, LED4_Pin);
        LED.status = AllFlashLight; // 以初始状态开始闪烁
        break;

    case WARNING:
        /*以对角线 交替闪烁*/
        LED_ON(LED1_GPIO_Port, LED1_Pin);
        LED_ON(LED3_GPIO_Port, LED3_Pin);
        LED_OFF(LED2_GPIO_Port, LED2_Pin);
        LED_OFF(LED4_GPIO_Port, LED4_Pin);
        LED.status = AllFlashLight; // 以初始状态开始闪烁
        break;

    case DANGEROUS:
        /*常亮一会，闪烁一下*/
        LED_count++;
        if (LED_count < 10)
        {
            LED_ON(LED1_GPIO_Port, LED1_Pin);
            LED_ON(LED2_GPIO_Port, LED2_Pin);
            LED_ON(LED3_GPIO_Port, LED3_Pin);
            LED_ON(LED4_GPIO_Port, LED4_Pin);
        }
        else if (LED_count < 12)
        {
            LED_Toggle(LED1_GPIO_Port, LED1_Pin);
            LED_Toggle(LED2_GPIO_Port, LED2_Pin);
            LED_Toggle(LED3_GPIO_Port, LED3_Pin);
            LED_Toggle(LED4_GPIO_Port, LED4_Pin);
        }
        else
        {
            LED_count = 0;
        }
        break;
    default:
        LED.status = AlwaysOff;
        break;
    }
}

void APP_FLIGHT_Vol_Check(void)
{
    /*
    可以理解为一阶低通滤波或偏差积分
    */
    bat_val += 0.2 * ((ADC_Value[0] * 3.3 / 4095 * 2) - bat_val);
    printf("通过偏差值获得电池电压:%1.f", bat_val);
}

void App_Flight_MPU_Data(void)
{
    // 直接读取加速度计三轴数据（校准后数据）
    Int_MPU6050_ReadAccelCalibrated(&accel);

    // 直接读取陀螺仪三轴数据（校准后数据）
    Int_MPU6050_ReadGyroCalibrated(&gyro);

    MPU6050.ax = accel.x;
    MPU6050.ay = accel.y;
    MPU6050.az = accel.z;
    MPU6050.gx = gyro.x;
    MPU6050.gy = gyro.y;
    MPU6050.gz = gyro.z;

    /*=====对加速度进行简易的一维卡尔曼滤波==========*/
    Common_Filter_KalmanFilter(&kfs[0], MPU6050.ax);
    MPU6050.ax = (int16_t)kfs[0].out;
    Common_Filter_KalmanFilter(&kfs[1], MPU6050.ay);
    MPU6050.ay = (int16_t)kfs[1].out;
    Common_Filter_KalmanFilter(&kfs[2], MPU6050.az);
    MPU6050.az = (int16_t)kfs[2].out;

    /*========对角速度进行简易的一维低通滤波========*/

    static int16_t lastGyro[3] = {0};
    MPU6050.gx = 0.85 * lastGyro[0] + 0.15 * MPU6050.gx;
    lastGyro[0] = MPU6050.gx;
    MPU6050.gy = 0.85 * lastGyro[0] + 0.15 * MPU6050.gy;
    lastGyro[0] = MPU6050.gy;
    MPU6050.gz = 0.85 * lastGyro[0] + 0.15 * MPU6050.gz;
    lastGyro[0] = MPU6050.gz;
}

/**
 * @description: 解析收到的遥控数据并校验
 * @param {uint8_t} *buf*buf 接收到的遥控数据
 * @param {uint8_t} len 数组长度
 * @return {*}
 */
void App_Flight_Remote_Check(uint8_t *buf, uint8_t len)
{
    connect_flag++;
    if (connect_flag == 1)
    {

        uint32_t rc_sum = 0, flight_sum = 0;
        /*1、帧头、功能字校验*/
        if (!((*buf == 0xAA) && (*(buf + 1) == 0xAF)))
        {
            return;
        }

        /*2、对校验和的校验*/
        /*2.1取出校验和*/
        rc_sum = *(buf + len - 4) << 24 | *(buf + len - 3) << 16 | *(buf + len - 2) << 8 | *(buf + len - 1);
        /*2.2 通过接受的数据，自己计算校验和*/
        for (uint8_t i = 0; i < len - 4; i++)
        {
            flight_sum += buf[i];
        }
        /*2.3 比较*/
        if (flight_sum != rc_sum)
        {
            /*计算的校验和不等于本身的校验和，非法数据，直接丢弃*/
            return;
        }
        /*3、判断功能字，进行相应处理，这里只有遥控功能，0x03*/
        if (*(buf + 2) == 0x03)
        {
            /*取出遥控数据*/
            remote.THR = (int16_t)(*(buf + 4) << 8 | *(buf + 5));
            remote.YAW = (int16_t)(*(buf + 6) << 8 | *(buf + 7));
            remote.ROL = (int16_t)(*(buf + 8) << 8 | *(buf + 9));
            remote.PIT = (int16_t)(*(buf + 10) << 8 | *(buf + 11));
            /*取出辅助通道数据*/
            remote.AUX1 = (int16_t)(*(buf + 12) << 8 | *(buf + 13));
            remote.AUX2 = (int16_t)(*(buf + 14) << 8 | *(buf + 15));
            remote.AUX3 = (int16_t)(*(buf + 16) << 8 | *(buf + 17));
            remote.AUX4 = (int16_t)(*(buf + 18) << 8 | *(buf + 19));
            remote.AUX5 = (int16_t)(*(buf + 20) << 8 | *(buf + 21));
            remote.AUX6 = (int16_t)(*(buf + 22) << 8 | *(buf + 23));

            /*===============测试，打印解析完的数据=============*/
            //    printf("THR=%d\r\n",remote.THR);
            //    printf("YAW=%d\r\n",remote.YAW);
            //    printf("ROL=%d\r\n",remote.ROL);
            //    printf("PIT=%d\r\n",remote.PIT);
        }
    }
    if (connect_flag > 1000) // 长时间失联，flag会加到一个很大的数，为了避免越界，到了一定数，重置为310
    {
        connect_flag = 310; // 这里复位值，参考失联处理函数的判断时间
    }
}

/**
 * @description: 检测解锁指令是否完成，管理无人机控制状态，摇杆解锁后长时间不使用再次锁定
 * @return {*}
 */
void App_Flight_RC_Unlock(void)
{
    /*解锁指令：油门最低--》油门最高--》油门最低--》》解锁*/
    static uint16_t time_count = 0;
    static uint8_t status = WAITING_1;
    if (status == ENMERGENCY_0)
    {
        /*为了安全，加一道判断，如果是紧急状态，直接退出*/
        status = EXIT;
    }

    switch (status)
    {
    case WAITING_1:
        if (remote.THR < 1030)
        {
            /*油门是最低，准备进入第二阶段*/
            status = WAITING_2;
        }
        break;
    case WAITING_2:
        if (remote.THR > 1900)
            /*油门是最高且保持了500ms以上，准备进入第三阶段*/
            if (++time_count > 50) // 假设该函数10ms调用一次，50*10ms=500ms
            {
                status = WAITING_3;
                time_count = 0;
            }
        break;
    case WAITING_3:
        /*油门是最低，准备解锁*/
        if (remote.THR < 1030)
        {
            status = WAITING_4;
        }
        break;
    case WAITING_4:
        /*阶段四：前面解锁步骤完成，进行解锁后的处理，比如标志位*/
        /*将解锁状态标志位，置为1，表示解锁完成，方便其他函数做判断*/
        rc_unlock_flag = UNLOCK;
        status = PROCESS;
        break;
    case PROCESS:
        /*完成所有解锁操作，可以解锁*/
        rc_unlock_flag = UNLOCK;
        /*为了安全，长时间不操作，再次锁定*/
        if (remote.THR < 1030)
        {
            /*油门一直处于最低位，说明没有操作，开始计时*/
            if (++time_count > 1000)
            {
                status = WAITING_1;
                time_count = 0;
                rc_unlock_flag = LOCK;
            }
        }
        /*如果标志位被清零，直接退出控制，进入退出状态*/
        if (rc_unlock_flag == LOCK)
        {
            status = EXIT;
        }

    case EXIT:
        rc_unlock_flag = LOCK;
        time_count = 0;
        status = WAITING_1;
        break;
    default:
        status = EXIT;
        break;
    }
}

/**
 * @description: 遥控指令解析（比如解锁指令），添加失联后的处理逻辑
 * @return {*}
 */
void App_Flight_RC_Analysis(void)
{
    static uint16_t down_count = 0;
    if (connect_flag == 1)
    {
        /*执行解锁指令*/
        App_Flight_RC_Unlock();
    }
    else
    {
        if (connect_flag > 300)

        { /*失联了*/

            printf("remote disconnect...\r\n");

            /*2、慢慢降低油门落地*/

            /*2.1除了油门全部归中*/
            remote.PIT = 1500;
            remote.ROL = 1500;
            remote.YAW = 1500;
            /*2.2原先油门或通过此函数减小到很低直接清*/
            if (remote.THR < 1200)
            {
                remote.THR = 1000;
                printf("restart 2.4G \r\n");
                while (NRF24L01_Check())
                    ;
                NRF24L01_Init();
                NRF24L01_RX_Mode();
                printf("restart 2.4G success\r\n");
            }
            /*2.3原先油门不算低，缓慢降低油门值*/
            else
            {
                if (down_count++ > 100) // 假设10ms执行一次，100次=1s
                {
                    down_count = 0;
                }
            }
        }
    }
}
/**
 * @description: 判断是否解锁后开始pid计算
 * @return {*}
 */
void App_Flight_PID_Control(void)
{
    static uint8_t status = WAITING_1;
    switch (status)
    {
        case WAITING_1:
        /*1、阶段一：根据标志位判断是否解锁，则进入阶段二*/
        {
            if(rc_unlock_flag==1)
            {
                status=WAITING_2;
            }
        }
        break;
        /*2、阶段二：复位PID，进入正式PID计算*/
        case WAITING_2:
        Reset_PID(PID_ALL,6);
        status=PROCESS;
        break;
        /*3、正式阶段，PID计算*/
        case PROCESS:
        /*code*/
        /*赋值测量值*/
        PIDPitch.measure=eulerAngle.pitch;
        PIDRoll.measure=eulerAngle.roll;
        PIDYaw.measure=eulerAngle.yaw;
        PIDRateX.measure=gyroAccel.gyro.x;
        PIDRateY.measure=gyroAccel.gyro.y;
        PIDRateZ.measure=gyroAccel.gyro.y;
        /*
        俯仰角---》》y轴角速度
        横滚角---》》x轴角速度
        偏航角---》》z轴角速度
        注意MPU6050单个轴与旋转方向的对应关系
        
        */
        Common_Serial_PID(&PIDPitch,&PIDRateY);
        Common_Serial_PID(&PIDRoll,&PIDRateX);
        Common_Serial_PID(&PIDYaw,&PIDRateZ);

        break;

        default:
        break;
    }
}

/**
 * @description: 根据标志位判断是否飞控是否处于解锁状态后根据情况完成电机控制
 * @return {*}
 */
void App_Flight_Motor_Control(void)
{
    static uint8_t status = WAITING_1;
    switch (status)
    {
        case WAITING_1:
       /*阶段一：PWM=0，判断标志位*/
        motor1=motor2=motor3=motor4=0;
        if(rc_unlock_flag==1)
        {
            status=WAITING_2;
        }

        break;
        
        case WAITING_2:
        /*阶段二： 判断油门动了>1100，进入正式控制*/

        if(remote.THR>1100)
        {
            status=PROCESS;
        }
        break;
       
        case PROCESS:
         /*正式控制*/
        /*1、摇杆值转换成pwm的范围值*/
        motor1=motor2=motor3=motor4=remote.THR-1000;

        /*2、安全考虑，如果油门低，直接不转了*/
        if(remote.THR<1050)
        {
            motor1=motor2=motor3=motor4=0;
            break;
        }
        /*3、预留100给PID控制*/
        LIMIT(motor1,900);
        LIMIT(motor2,900);
        LIMIT(motor3,900);
        LIMIT(motor4,900);
        /*4、加上3个PID的值*/
        motor1+=PIDRateX.out+PIDRateY.out+PIDRateZ.out;//右后
        motor2+=PIDRateX.out-PIDRateY.out-PIDRateZ.out;//右前
        motor3+=-PIDRateX.out-PIDRateY.out+PIDRateZ.out;//左前
        motor4+=-PIDRateX.out+PIDRateY.out-PIDRateZ.out;//左后
        /*5、限制最终值*/
        LIMIT(motor1,1000);
        LIMIT(motor2,1000);
        LIMIT(motor3,1000);
        LIMIT(motor4,1000);
        break;

        default:
        break;
    }
    __HAL_TIM_SetCompare(&htim3,TIM_CHANNEL_1,motor3);//左前
    __HAL_TIM_SetCompare(&htim2,TIM_CHANNEL_2,motor2);//右前
    __HAL_TIM_SetCompare(&htim4,TIM_CHANNEL_4,motor4);//左后
    __HAL_TIM_SetCompare(&htim1,TIM_CHANNEL_3,motor1);//右后

}

/**
 * @description: 初始化PID参数
 * @return {*}
 */
void App_PID_Param_Init(void)
{
    /*内环*/
    PIDRateX.kp=0.0f;
    PIDRateY.kp=0.0f;
    PIDRateZ.kp=0.0f;

    PIDRateX.ki=0.0f;
    PIDRateY.ki=0.0f;
    PIDRateZ.ki=0.0f;
    
    PIDRateX.kd=0.0f;
    PIDRateY.kd=0.0f;
    PIDRateZ.kd=0.0f;

    /*外环*/
    PIDPitch.kp=0.0f;
    PIDRoll.kp=0.0f;
    PIDYaw.kp=0.0f;

    PIDPitch.ki=0.0f;
    PIDRoll.ki=0.0f;
    PIDYaw.ki=0.0f;

    PIDPitch.kd=0.0f;
    PIDRoll.kd=0.0f;
    PIDYaw.kd=0.0f;
}


