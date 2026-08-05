#include "iic_soft.h"
#include <stddef.h>

/* -------------------- 内部延时与IO操作 -------------------- */

static void I2C_Soft_Delay(uint32_t us) {
    // 使用循环延时，根据CPU频率计算
    uint32_t cycles = (I2C_SOFT_CPU_FREQ / 1000000UL) * us / 4;   // 约4个周期/循环
    while (cycles--) {
        __NOP();
    }
}

/* 设置SCL电平 */
static inline void I2C_Soft_Set_SCL(I2C_Soft_Handle_t *hi2c, uint8_t state) {
    HAL_GPIO_WritePin(hi2c->SCL_Port, hi2c->SCL_Pin, (GPIO_PinState)state);
}

/* 设置SDA电平 */
static inline void I2C_Soft_Set_SDA(I2C_Soft_Handle_t *hi2c, uint8_t state) {
    HAL_GPIO_WritePin(hi2c->SDA_Port, hi2c->SDA_Pin, (GPIO_PinState)state);
}

/* 读取SDA电平 */
static inline uint8_t I2C_Soft_Read_SDA(I2C_Soft_Handle_t *hi2c) {
    return HAL_GPIO_ReadPin(hi2c->SDA_Port, hi2c->SDA_Pin);
}

/* 读取SCL电平 */
static inline uint8_t I2C_Soft_Read_SCL(I2C_Soft_Handle_t *hi2c) {
    return HAL_GPIO_ReadPin(hi2c->SCL_Port, hi2c->SCL_Pin);
}

/* -------------------- 公共接口实现 -------------------- */
void I2C_Soft_Init(I2C_Soft_Handle_t *hi2c,
                   GPIO_TypeDef* SCL_Port, uint16_t SCL_Pin,
                   GPIO_TypeDef* SDA_Port, uint16_t SDA_Pin,
                   uint32_t delay_us, uint32_t timeout_ms) {
    hi2c->SCL_Port  = SCL_Port;
    hi2c->SCL_Pin   = SCL_Pin;
    hi2c->SDA_Port  = SDA_Port;
    hi2c->SDA_Pin   = SDA_Pin;
    hi2c->DelayUs   = delay_us;
    hi2c->TimeoutMs = timeout_ms;

    // 释放总线
    HAL_GPIO_WritePin(hi2c->SCL_Port, hi2c->SCL_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(hi2c->SDA_Port, hi2c->SDA_Pin, GPIO_PIN_SET);
    I2C_Soft_Delay(hi2c->DelayUs);
}

HAL_StatusTypeDef I2C_Soft_Start(I2C_Soft_Handle_t *hi2c) {
    // 先释放 SCL 和 SDA（处理 Repeated Start 场景：
    // 上一条 WriteByte 结束后 SCL=0，需要先释放才能做起始条件）
    I2C_Soft_Set_SCL(hi2c, GPIO_PIN_SET);
    I2C_Soft_Set_SDA(hi2c, GPIO_PIN_SET);

    // 等待总线实际变为高电平（上拉电阻 + 从机时钟拉伸）
    uint32_t tick = HAL_GetTick();
    while (I2C_Soft_Read_SCL(hi2c) != GPIO_PIN_SET ||
           I2C_Soft_Read_SDA(hi2c) != GPIO_PIN_SET) {
        if ((HAL_GetTick() - tick) >= hi2c->TimeoutMs) {
            return HAL_TIMEOUT;
        }
    }

    // 产生起始条件：SDA在SCL高时从高到低
    I2C_Soft_Set_SDA(hi2c, GPIO_PIN_RESET);
    I2C_Soft_Delay(hi2c->DelayUs);
    I2C_Soft_Set_SCL(hi2c, GPIO_PIN_RESET);
    I2C_Soft_Delay(hi2c->DelayUs);

    return HAL_OK;
}

HAL_StatusTypeDef I2C_Soft_Stop(I2C_Soft_Handle_t *hi2c) {
    // 产生停止条件：SDA在SCL高时从低到高
    I2C_Soft_Set_SDA(hi2c, GPIO_PIN_RESET);
    I2C_Soft_Set_SCL(hi2c, GPIO_PIN_SET);
    I2C_Soft_Delay(hi2c->DelayUs);
    I2C_Soft_Set_SDA(hi2c, GPIO_PIN_SET);
    I2C_Soft_Delay(hi2c->DelayUs);

    return HAL_OK;
}

HAL_StatusTypeDef I2C_Soft_WriteByte(I2C_Soft_Handle_t *hi2c, uint8_t data) {
    // 发送8位数据（MSB先）
    for (uint8_t i = 0; i < 8; i++) {
        I2C_Soft_Set_SCL(hi2c, GPIO_PIN_RESET);
        if (data & 0x80) {
            I2C_Soft_Set_SDA(hi2c, GPIO_PIN_SET);
        } else {
            I2C_Soft_Set_SDA(hi2c, GPIO_PIN_RESET);
        }
            I2C_Soft_Delay(hi2c->DelayUs);   // 数据建立时间
        I2C_Soft_Set_SCL(hi2c, GPIO_PIN_SET);
            I2C_Soft_Delay(hi2c->DelayUs);   // 高电平采样
        data <<= 1;
    }

    // 第9个时钟：释放SDA，读取ACK
    I2C_Soft_Set_SCL(hi2c, GPIO_PIN_RESET);
    I2C_Soft_Set_SDA(hi2c, GPIO_PIN_SET);      // 释放SDA
    I2C_Soft_Delay(hi2c->DelayUs);
    I2C_Soft_Set_SCL(hi2c, GPIO_PIN_SET);
    I2C_Soft_Delay(hi2c->DelayUs);

    uint8_t ack = I2C_Soft_Read_SDA(hi2c);     // 0=ACK, 1=NACK

    I2C_Soft_Set_SCL(hi2c, GPIO_PIN_RESET);
    I2C_Soft_Delay(hi2c->DelayUs);

    return (ack == GPIO_PIN_RESET) ? HAL_OK : HAL_ERROR;
}

uint8_t I2C_Soft_ReadByte(I2C_Soft_Handle_t *hi2c, uint8_t ack) {
    uint8_t data = 0;

    for (uint8_t i = 0; i < 8; i++) {
        data <<= 1;
        I2C_Soft_Set_SCL(hi2c, GPIO_PIN_RESET);
        I2C_Soft_Delay(hi2c->DelayUs);
        I2C_Soft_Set_SCL(hi2c, GPIO_PIN_SET);
        I2C_Soft_Delay(hi2c->DelayUs);
        if (I2C_Soft_Read_SDA(hi2c) == GPIO_PIN_SET) {
            data |= 0x01;
        }
    }

    // 发送ACK或NACK
    I2C_Soft_Set_SCL(hi2c, GPIO_PIN_RESET);
    if (ack) {
        I2C_Soft_Set_SDA(hi2c, GPIO_PIN_RESET);   // ACK（低）
    } else {
        I2C_Soft_Set_SDA(hi2c, GPIO_PIN_SET);     // NACK（高）
    }
    I2C_Soft_Delay(hi2c->DelayUs);
    I2C_Soft_Set_SCL(hi2c, GPIO_PIN_SET);
    I2C_Soft_Delay(hi2c->DelayUs);
    I2C_Soft_Set_SCL(hi2c, GPIO_PIN_RESET);
    I2C_Soft_Set_SDA(hi2c, GPIO_PIN_SET);         // 释放SDA
    I2C_Soft_Delay(hi2c->DelayUs);

    return data;
}

/* 多字节写 */
HAL_StatusTypeDef I2C_Soft_WriteMulti(I2C_Soft_Handle_t *hi2c,
                                      uint8_t dev_addr,
                                      uint8_t reg_addr,
                                      uint8_t *data,
                                      uint16_t len) {
    if (I2C_Soft_Start(hi2c) != HAL_OK) return HAL_ERROR;

    // 发送设备地址+写位
    if (I2C_Soft_WriteByte(hi2c, (dev_addr << 1) | 0x00) != HAL_OK) {
        I2C_Soft_Stop(hi2c);
        return HAL_ERROR;
    }
    // 发送寄存器地址
    if (I2C_Soft_WriteByte(hi2c, reg_addr) != HAL_OK) {
        I2C_Soft_Stop(hi2c);
        return HAL_ERROR;
    }
    // 发送数据
    for (uint16_t i = 0; i < len; i++) {
        if (I2C_Soft_WriteByte(hi2c, data[i]) != HAL_OK) {
            I2C_Soft_Stop(hi2c);
            return HAL_ERROR;
        }
    }
    I2C_Soft_Stop(hi2c);
    return HAL_OK;
}

/* 多字节读 */
HAL_StatusTypeDef I2C_Soft_ReadMulti(I2C_Soft_Handle_t *hi2c,
                                     uint8_t dev_addr,
                                     uint8_t reg_addr,
                                     uint8_t *data,
                                     uint16_t len) {
    if (len == 0) return HAL_OK;

    // 写寄存器地址
    if (I2C_Soft_Start(hi2c) != HAL_OK) return HAL_ERROR;
    if (I2C_Soft_WriteByte(hi2c, (dev_addr << 1) | 0x00) != HAL_OK) {
        I2C_Soft_Stop(hi2c);
        return HAL_ERROR;
    }
    if (I2C_Soft_WriteByte(hi2c, reg_addr) != HAL_OK) {
        I2C_Soft_Stop(hi2c);
        return HAL_ERROR;
    }

    // 重复起始 + 设备地址读
    if (I2C_Soft_Start(hi2c) != HAL_OK) return HAL_ERROR;
    if (I2C_Soft_WriteByte(hi2c, (dev_addr << 1) | 0x01) != HAL_OK) {
        I2C_Soft_Stop(hi2c);
        return HAL_ERROR;
    }

    // 读取数据
    for (uint16_t i = 0; i < len; i++) {
        uint8_t ack = (i < len - 1) ? 1 : 0;   // 最后一个字节发NACK
        data[i] = I2C_Soft_ReadByte(hi2c, ack);
    }

    I2C_Soft_Stop(hi2c);
    return HAL_OK;
}