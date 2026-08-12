#include "MPU6050.h"
#include "iic_soft.h"
#include "stm32f1xx_hal.h"
/* ==================== 硬件引脚配置（修改此处即可） ==================== */
#define MPU6050_SCL_PORT        GPIOB
#define MPU6050_SCL_PIN         GPIO_PIN_10
#define MPU6050_SDA_PORT        GPIOB
#define MPU6050_SDA_PIN         GPIO_PIN_11

#define MPU6050_I2C_DELAY_US    0
#define MPU6050_I2C_TIMEOUT_MS  100

/* ==================== 内部句柄 ==================== */
static I2C_Soft_Handle_t MPU6050_I2C_Handle;

/* ==================== 底层读写函数（修正后） ==================== */

/**
  * @brief 向MPU6050写入一个字节
  * @param regaddr 寄存器地址
  * @param data    要写入的数据
  */
static void MPU6050_WriteReg(uint8_t regaddr, uint8_t data)
{
    I2C_Soft_Start(&MPU6050_I2C_Handle);
    I2C_Soft_WriteByte(&MPU6050_I2C_Handle, MPU6050_ADDR_WRITE);  // 0xD0
    I2C_Soft_WriteByte(&MPU6050_I2C_Handle, regaddr);
    I2C_Soft_WriteByte(&MPU6050_I2C_Handle, data);
    I2C_Soft_Stop(&MPU6050_I2C_Handle);
}

/**
  * @brief 从MPU6050读取一个字节
  * @param regaddr 寄存器地址
  * @return 读取到的数据
  */
static uint8_t MPU6050_ReadReg(uint8_t regaddr)
{
    uint8_t data = 0;

    // 1. 写寄存器地址（写操作）
    if (I2C_Soft_Start(&MPU6050_I2C_Handle) != HAL_OK) return 0;
    if (I2C_Soft_WriteByte(&MPU6050_I2C_Handle, MPU6050_ADDR_WRITE) != HAL_OK) {
        I2C_Soft_Stop(&MPU6050_I2C_Handle);
        return 0;
    }
    if (I2C_Soft_WriteByte(&MPU6050_I2C_Handle, regaddr) != HAL_OK) {
        I2C_Soft_Stop(&MPU6050_I2C_Handle);
        return 0;
    }

    // 2. 重复起始 + 读操作
    if (I2C_Soft_Start(&MPU6050_I2C_Handle) != HAL_OK) {
        I2C_Soft_Stop(&MPU6050_I2C_Handle);
        return 0;
    }
    if (I2C_Soft_WriteByte(&MPU6050_I2C_Handle, MPU6050_ADDR_READ) != HAL_OK) {
        I2C_Soft_Stop(&MPU6050_I2C_Handle);
        return 0;
    }
    data = I2C_Soft_ReadByte(&MPU6050_I2C_Handle, 0);            // 最后一个字节发 NACK
    I2C_Soft_Stop(&MPU6050_I2C_Handle);

    return data;
}

/**
  * @brief 从MPU6050连续读取多个字节
  * @param regaddr 起始寄存器地址
  * @param data    数据缓冲区
  * @param len     读取长度
  */
static void MPU6050_ReadRegs(uint8_t regaddr, uint8_t *data, uint8_t len)
{
    // 直接委托给 I2C_Soft_ReadMulti，它内部完整处理：
    // Start → 写设备地址 → 写寄存器地址 → Repeated Start → 读设备地址 → 读数据 → Stop
    I2C_Soft_ReadMulti(&MPU6050_I2C_Handle,
                       MPU6050_ADDR_7BIT,
                       regaddr,
                       data,
                       len);
}

/* ==================== 对外接口 ==================== */

/**
  * @brief 初始化MPU6050（含GPIO配置和上电延时）
  */
void MPU6050_Init(void)
{
    I2C_Soft_Init(&MPU6050_I2C_Handle,
                  MPU6050_SCL_PORT, MPU6050_SCL_PIN,
                  MPU6050_SDA_PORT, MPU6050_SDA_PIN,
                  MPU6050_I2C_DELAY_US,
                  MPU6050_I2C_TIMEOUT_MS);

    // 5. 配置MPU6050寄存器
    MPU6050_WriteReg(MPU6050_PWR_MGMT_1, 0x01);   // 退出睡眠，时钟源为X轴陀螺仪
    MPU6050_WriteReg(MPU6050_PWR_MGMT_2, 0x00);   // 所有轴不待机
    MPU6050_WriteReg(MPU6050_SMPLRT_DIV, 0x07);   // 采样率分频目前1ms更新一次
    MPU6050_WriteReg(MPU6050_CONFIG, 0x00);       // 不进行滤波
    MPU6050_WriteReg(MPU6050_GYRO_CONFIG, 0x08);  // ±500°/s
    MPU6050_WriteReg(MPU6050_ACCEL_CONFIG, 0x08); // ±4g

    // 可选：检查WHO_AM_I以验证通信
    // uint8_t id = MPU6050_GetID();
    // if (id != 0x68) { /* 通信异常处理 */ }
}

/**
  * @brief 读取WHO_AM_I寄存器（用于验证通信）
  * @return 0x68 表示正常
  */
uint8_t MPU6050_GetID(void)
{
    return MPU6050_ReadReg(MPU6050_WHO_AM_I);
}

/**
  * @brief 读取所有传感器数据
  * @param pram 输出参数结构体指针
  */
void MPU6050_GetData(MPU6050_pram *pram)
{
    uint8_t Data[14];

    // 从 ACCEL_XOUT_H 开始连续读取14个字节
    MPU6050_ReadRegs(MPU6050_ACCEL_XOUT_H, Data, 14);

    // 拼接数据（大端模式）
    pram->ACC_X  = (int16_t)((Data[0] << 8) | Data[1]);
    pram->ACC_Y  = (int16_t)((Data[2] << 8) | Data[3]);
    pram->ACC_Z  = (int16_t)((Data[4] << 8) | Data[5]);
    // Data[6-7] 为温度，此处跳过
    pram->GYRO_X = (int16_t)((Data[8] << 8) | Data[9]);
    pram->GYRO_Y = (int16_t)((Data[10] << 8) | Data[11]);
    pram->GYRO_Z = (int16_t)((Data[12] << 8) | Data[13]);
}