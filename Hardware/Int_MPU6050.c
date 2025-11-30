#include "Int_MPU6050.h"

// MPU6050 设备状态
static MPU6050_Status_t mpu6050_status = MPU6050_STATUS_NOT_INITIALIZED;

// 通过I2C对MPU6050内的某个寄存器进行写操作
HAL_StatusTypeDef Int_MPU6050_WriteReg(uint8_t regAddr, uint8_t data)
{
    HAL_StatusTypeDef status;
    
    status = HAL_I2C_Mem_Write(&hi2c1, MPU6050_ADDR, (uint16_t)regAddr, 
                              I2C_MEMADD_SIZE_8BIT, &data, 1, 1000);
    
    if (status != HAL_OK) {
        mpu6050_status = MPU6050_STATUS_ERROR;
    }
    
    return status;
}

// 通过I2C对MPU6050内的寄存器进行连续读操作
HAL_StatusTypeDef Int_MPU6050_ReadRegs(uint8_t regStartAddr, uint8_t *pBuff, uint16_t len)
{
    HAL_StatusTypeDef status;
    
    status = HAL_I2C_Mem_Read(&hi2c1, MPU6050_ADDR, regStartAddr, 
                             I2C_MEMADD_SIZE_8BIT, pBuff, len, 1000);
    
    if (status != HAL_OK) {
        mpu6050_status = MPU6050_STATUS_ERROR;
    }
    
    return status;
}

// 获取MPU6050设备状态
MPU6050_Status_t Int_MPU6050_GetStatus(void)
{
    return mpu6050_status;
}

// 重置MPU6050设备状态
void Int_MPU6050_ResetStatus(void)
{
    mpu6050_status = MPU6050_STATUS_NOT_INITIALIZED;
}

HAL_StatusTypeDef Int_MPU6050_Init(void)
{
    HAL_StatusTypeDef status;
    
    // 重置设备状态
    mpu6050_status = MPU6050_STATUS_NOT_INITIALIZED;
    
    // 1. 让6050里的所有寄存器复位
    status = Int_MPU6050_WriteReg(MPU6050_REG_PWR_MGMT_1, 0x80);
    if (status != HAL_OK) {
        mpu6050_status = MPU6050_STATUS_ERROR;
        return status;
    }
    
    HAL_Delay(150);
    
    // 让 6050退出睡眠模式
    status = Int_MPU6050_WriteReg(MPU6050_REG_PWR_MGMT_1, 0x00);
    if (status != HAL_OK) {
        mpu6050_status = MPU6050_STATUS_ERROR;
        return status;
    }

    // 2. 让6050的陀螺仪量程为±2000dps
    status = Int_MPU6050_WriteReg(MPU6050_REG_GYRO_CONFIG, 0x18);
    if (status != HAL_OK) {
        mpu6050_status = MPU6050_STATUS_ERROR;
        return status;
    }
    
    // 3. 让6050的加速度量程为±2g
    status = Int_MPU6050_WriteReg(MPU6050_REG_ACCEL_CONFIG, 0x00);
    if (status != HAL_OK) {
        mpu6050_status = MPU6050_STATUS_ERROR;
        return status;
    }

    // 4. 让6050的DLFP只开1档 如果开太高 会引入过高的延迟 不太好。
    status = Int_MPU6050_WriteReg(MPU6050_REG_CONFIG, 0x01);
    if (status != HAL_OK) {
        mpu6050_status = MPU6050_STATUS_ERROR;
        return status;
    }

    // 5. 6050的采样率保持1khz 不分频
    status = Int_MPU6050_WriteReg(MPU6050_REG_SMPRT_DIV, 0x00);
    if (status != HAL_OK) {
        mpu6050_status = MPU6050_STATUS_ERROR;
        return status;
    }

    // 6. 关闭所有中断
    status = Int_MPU6050_WriteReg(MPU6050_REG_INT_ENABLE, 0x00);
    if (status != HAL_OK) {
        mpu6050_status = MPU6050_STATUS_ERROR;
        return status;
    }

    // 7. 关闭FIFO使能 关闭主I2C
    status = Int_MPU6050_WriteReg(MPU6050_REG_USER_CTRL, 0x00);
    if (status != HAL_OK) {
        mpu6050_status = MPU6050_STATUS_ERROR;
        return status;
    }

    // 8. 关闭所有的FIFO的子开关
    status = Int_MPU6050_WriteReg(MPU6050_REG_FIFO_EN, 0x00);
    if (status != HAL_OK) {
        mpu6050_status = MPU6050_STATUS_ERROR;
        return status;
    }

    // 9. 选择了X轴的机械时钟源
    status = Int_MPU6050_WriteReg(MPU6050_REG_PWR_MGMT_1, 0x01);
    if (status != HAL_OK) {
        mpu6050_status = MPU6050_STATUS_ERROR;
        return status;
    }

    // 10. 6个轴 都不需要待机
    status = Int_MPU6050_WriteReg(MPU6050_REG_PWR_MGMT_2, 0x00);
    if (status != HAL_OK) {
        mpu6050_status = MPU6050_STATUS_ERROR;
        return status;
    }

    // 设置设备状态为就绪
    mpu6050_status = MPU6050_STATUS_READY;
    
    // 执行校准
    Int_MPU6050_Calibration();
    
    return HAL_OK;
}

uint8_t MPU6050_Raw_Data_Buffer[14];
HAL_StatusTypeDef Int_MPU6050_ReadDataRAW(ACCEL_t *accel, GYRO_t *gyro)
{
    HAL_StatusTypeDef status;
    
    // 检查设备状态
    if (mpu6050_status != MPU6050_STATUS_READY) {
        return HAL_ERROR;
    }
    
    status = Int_MPU6050_ReadRegs(MPU6050_REG_ACCEL_XOUT_H, MPU6050_Raw_Data_Buffer, 14);
    
    if (status != HAL_OK) {
        return status;
    }

    accel->x = (MPU6050_Raw_Data_Buffer[0] << 8) | MPU6050_Raw_Data_Buffer[1];
    accel->y = (MPU6050_Raw_Data_Buffer[2] << 8) | MPU6050_Raw_Data_Buffer[3];
    accel->z = (MPU6050_Raw_Data_Buffer[4] << 8) | MPU6050_Raw_Data_Buffer[5];

    gyro->x = (MPU6050_Raw_Data_Buffer[8] << 8) | MPU6050_Raw_Data_Buffer[9];
    gyro->y = (MPU6050_Raw_Data_Buffer[10] << 8) | MPU6050_Raw_Data_Buffer[11];
    gyro->z = (MPU6050_Raw_Data_Buffer[12] << 8) | MPU6050_Raw_Data_Buffer[13];
    
    return HAL_OK;
}

int16_t accel_x_avg = 0;
int16_t accel_y_avg = 0;
int16_t accel_z_avg = 0;
int16_t gyro_x_avg = 0;
int16_t gyro_y_avg = 0;
int16_t gyro_z_avg = 0;

void Int_MPU6050_Calibration(void)
{
    // 1. 先判断是否稳定（以角速度为标准 判断是否稳定）
    // 当前的角速度 减去上次的角速度 小于50 就让计数值++一次 计数值==400就稳定了
    GYRO_t last_gyro = {0};
    ACCEL_t current_accel = {0};
    GYRO_t current_gyro = {0};

    uint16_t count = 0;
    int32_t accel_x_sum = 0;
    int32_t accel_y_sum = 0;
    int32_t accel_z_sum = 0;
    int32_t gyro_x_sum = 0;
    int32_t gyro_y_sum = 0;
    int32_t gyro_z_sum = 0;
    while (1)
    {

        Int_MPU6050_ReadDataRAW(&current_accel, &current_gyro);
        if ((abs(current_gyro.x - last_gyro.x) < 50) && (abs(current_gyro.y - last_gyro.y) < 50) && (abs(current_gyro.z - last_gyro.z) < 50))
        {
            count++;
            gyro_x_sum += current_gyro.x;
            gyro_y_sum += current_gyro.y;
            gyro_z_sum += current_gyro.z;
            accel_x_sum += current_accel.x;
            accel_y_sum += current_accel.y;
            accel_z_sum += current_accel.z;
        }
        else
        {
            count = 0;
            accel_x_sum = 0;
            accel_y_sum = 0;
            accel_z_sum = 0;
            gyro_x_sum = 0;
            gyro_y_sum = 0;
            gyro_z_sum = 0;
        }
        last_gyro = current_gyro;
        if (count == 400)
        {
            accel_x_avg = accel_x_sum / 400;
            accel_y_avg = accel_y_sum / 400;
            accel_z_avg = accel_z_sum / 400;
            gyro_x_avg = gyro_x_sum / 400;
            gyro_y_avg = gyro_y_sum / 400;
            gyro_z_avg = gyro_z_sum / 400;

            break;
        }
        HAL_Delay(1);
    }
}

void Int_MPU6050_ReadDataByCalibration(ACCEL_t *accel, GYRO_t *gyro)
{
    Int_MPU6050_ReadDataRAW(accel, gyro);

    // 直接去做减去平均值的操作
    accel->x -= accel_x_avg;
    accel->y -= accel_y_avg;
    accel->z -= accel_z_avg;
    accel->z += 16384;
    gyro->x -= gyro_x_avg;
    gyro->y -= gyro_y_avg;
    gyro->z -= gyro_z_avg;

    // printf("accel: %d, %d, %d\r\n", accel->x, accel->y, accel->z);
    // printf("gyro: %d, %d, %d\n", gyro->x, gyro->y, gyro->z);
}

// 直接读取加速度计三轴数据（原始数据）
HAL_StatusTypeDef Int_MPU6050_ReadAccelRaw(ACCEL_t *accel)
{
    HAL_StatusTypeDef status;
    uint8_t buffer[6];
    
    // 检查设备状态
    if (mpu6050_status != MPU6050_STATUS_READY) {
        return HAL_ERROR;
    }
    
    status = Int_MPU6050_ReadRegs(MPU6050_REG_ACCEL_XOUT_H, buffer, 6);
    
    if (status != HAL_OK) {
        return status;
    }

    accel->x = (buffer[0] << 8) | buffer[1];
    accel->y = (buffer[2] << 8) | buffer[3];
    accel->z = (buffer[4] << 8) | buffer[5];
    
    return HAL_OK;
}

// 直接读取陀螺仪三轴数据（原始数据）
HAL_StatusTypeDef Int_MPU6050_ReadGyroRaw(GYRO_t *gyro)
{
    HAL_StatusTypeDef status;
    uint8_t buffer[6];
    
    // 检查设备状态
    if (mpu6050_status != MPU6050_STATUS_READY) {
        return HAL_ERROR;
    }
    
    status = Int_MPU6050_ReadRegs(MPU6050_REG_GYRO_XOUT_H, buffer, 6);
    
    if (status != HAL_OK) {
        return status;
    }

    gyro->x = (buffer[0] << 8) | buffer[1];
    gyro->y = (buffer[2] << 8) | buffer[3];
    gyro->z = (buffer[4] << 8) | buffer[5];
    
    return HAL_OK;
}

// 直接读取加速度计三轴数据（校准后数据）
void Int_MPU6050_ReadAccelCalibrated(ACCEL_t *accel)
{
    Int_MPU6050_ReadAccelRaw(accel);
    
    // 应用校准
    accel->x -= accel_x_avg;
    accel->y -= accel_y_avg;
    accel->z -= accel_z_avg;
    accel->z += 16384;  // 补偿重力加速度
}

// 直接读取陀螺仪三轴数据（校准后数据）
void Int_MPU6050_ReadGyroCalibrated(GYRO_t *gyro)
{
    Int_MPU6050_ReadGyroRaw(gyro);
    
    // 应用校准
    gyro->x -= gyro_x_avg;
    gyro->y -= gyro_y_avg;
    gyro->z -= gyro_z_avg;
}

// 直接读取所有三轴数据（原始数据）
HAL_StatusTypeDef Int_MPU6050_ReadAllRaw(ACCEL_t *accel, GYRO_t *gyro)
{
    return Int_MPU6050_ReadDataRAW(accel, gyro);
}

// 直接读取所有三轴数据（校准后数据）
void Int_MPU6050_ReadAllCalibrated(ACCEL_t *accel, GYRO_t *gyro)
{
    Int_MPU6050_ReadDataByCalibration(accel, gyro);
}
