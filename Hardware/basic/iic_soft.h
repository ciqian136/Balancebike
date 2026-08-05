#ifndef __IIC_SOFT_H
#define __IIC_SOFT_H

#include "stm32f1xx_hal.h"   // 根据实际MCU系列替换头文件

/* 如果用户未提供微秒延时函数，默认使用循环延时，需定义CPU频率（单位Hz） */
#ifndef I2C_SOFT_CPU_FREQ
#define I2C_SOFT_CPU_FREQ  72000000UL   // 默认72MHz，请根据实际修改
#endif
typedef struct {
    GPIO_TypeDef* SCL_Port;
    uint16_t      SCL_Pin;
    GPIO_TypeDef* SDA_Port;
    uint16_t      SDA_Pin;
    uint32_t      DelayUs;      // 半周期延时（微秒）
    uint32_t      TimeoutMs;    // 超时时间（毫秒）
    // 注意：不再有函数指针成员
} I2C_Soft_Handle_t;
/* -------------------- 接口函数 -------------------- */

void I2C_Soft_Init(I2C_Soft_Handle_t *hi2c,
                   GPIO_TypeDef* SCL_Port, uint16_t SCL_Pin,
                   GPIO_TypeDef* SDA_Port, uint16_t SDA_Pin,
                   uint32_t delay_us, uint32_t timeout_ms);

HAL_StatusTypeDef I2C_Soft_Start(I2C_Soft_Handle_t *hi2c);

HAL_StatusTypeDef I2C_Soft_Stop(I2C_Soft_Handle_t *hi2c);

HAL_StatusTypeDef I2C_Soft_WriteByte(I2C_Soft_Handle_t *hi2c, uint8_t data);

uint8_t I2C_Soft_ReadByte(I2C_Soft_Handle_t *hi2c, uint8_t ack);

HAL_StatusTypeDef I2C_Soft_WriteMulti(I2C_Soft_Handle_t *hi2c,
                                      uint8_t dev_addr,
                                      uint8_t reg_addr,
                                      uint8_t *data,
                                      uint16_t len);

HAL_StatusTypeDef I2C_Soft_ReadMulti(I2C_Soft_Handle_t *hi2c,
                                     uint8_t dev_addr,
                                     uint8_t reg_addr,
                                     uint8_t *data,
                                     uint16_t len);

#endif