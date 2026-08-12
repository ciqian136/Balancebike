//
// Created by USER on 2026/8/2.
//

#ifndef BASETEST_MPU6050_H
#define BASETEST_MPU6050_H
#include <stdint.h>
#include "iic_soft.h"
#define MPU6050_ADDR_7BIT    0x68    // 7位设备地址

// 8位地址（由7位左移得到）
#define MPU6050_ADDR_WRITE   (MPU6050_ADDR_7BIT << 1)      // 0xD0
#define MPU6050_ADDR_READ    ((MPU6050_ADDR_7BIT << 1) | 1) // 0xD1
/*各路寄存器*/
#define	MPU6050_SMPLRT_DIV		0x19
#define	MPU6050_CONFIG			0x1A
#define	MPU6050_GYRO_CONFIG		0x1B
#define	MPU6050_ACCEL_CONFIG	0x1C

#define	MPU6050_ACCEL_XOUT_H	0x3B
#define	MPU6050_ACCEL_XOUT_L	0x3C
#define	MPU6050_ACCEL_YOUT_H	0x3D
#define	MPU6050_ACCEL_YOUT_L	0x3E
#define	MPU6050_ACCEL_ZOUT_H	0x3F
#define	MPU6050_ACCEL_ZOUT_L	0x40
#define	MPU6050_TEMP_OUT_H		0x41
#define	MPU6050_TEMP_OUT_L		0x42
#define	MPU6050_GYRO_XOUT_H		0x43
#define	MPU6050_GYRO_XOUT_L		0x44
#define	MPU6050_GYRO_YOUT_H		0x45
#define	MPU6050_GYRO_YOUT_L		0x46
#define	MPU6050_GYRO_ZOUT_H		0x47
#define	MPU6050_GYRO_ZOUT_L		0x48

#define	MPU6050_PWR_MGMT_1		0x6B
#define	MPU6050_PWR_MGMT_2		0x6C
#define	MPU6050_WHO_AM_I		0x75

/* 满量程与换算系数(须与 MPU6050.c 中的寄存器配置保持一致) */
#define	MPU6050_ACCEL_FS_G		4.0f     /* 加速度计满量程 ±4g */
#define	MPU6050_GYRO_FS_DPS		500.0f   /* 陀螺仪满量程 ±500°/s */


typedef struct
{
    int16_t ACC_X;
    int16_t ACC_Y;
    int16_t ACC_Z;
    int16_t GYRO_X;
    int16_t GYRO_Y;
    int16_t GYRO_Z;
} MPU6050_pram;

void MPU6050_Init(void);
uint8_t MPU6050_GetID(void);
void MPU6050_GetData(MPU6050_pram *pram);

#endif //BASETEST_MPU6050_H