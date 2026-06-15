#ifndef BSP_IMU_H
#define BSP_IMU_H

#include "main.h"
#include <stdint.h>

#define ICM20948_ADDR_7BIT          0x68
#define ICM20948_ADDR_WRITE         ((ICM20948_ADDR_7BIT << 1) | 0x00)
#define ICM20948_ADDR_READ          ((ICM20948_ADDR_7BIT << 1) | 0x01)

/* Common registers */
#define ICM20948_REG_WHO_AM_I       0x00
#define ICM20948_REG_PWR_MGMT_1     0x06
#define ICM20948_REG_PWR_MGMT_2     0x07
#define ICM20948_REG_BANK_SEL       0x7F

#define ICM20948_PWR_DEVICE_RESET   0x80
#define ICM20948_PWR_CLK_AUTO       0x01
#define ICM20948_PWR_ENABLE_ALL     0x00

/* Bank select values */
#define ICM20948_BANK_0             0x00
#define ICM20948_BANK_1             0x10
#define ICM20948_BANK_2             0x20
#define ICM20948_BANK_3             0x30

/* Bank 0: acceleration */
#define ICM20948_REG_ACCEL_XOUT_H   0x2D
#define ICM20948_REG_ACCEL_XOUT_L   0x2E
#define ICM20948_REG_ACCEL_YOUT_H   0x2F
#define ICM20948_REG_ACCEL_YOUT_L   0x30
#define ICM20948_REG_ACCEL_ZOUT_H   0x31
#define ICM20948_REG_ACCEL_ZOUT_L   0x32

/* Bank 0: gyroscope */
#define ICM20948_REG_GYRO_XOUT_H    0x33
#define ICM20948_REG_GYRO_XOUT_L    0x34
#define ICM20948_REG_GYRO_YOUT_H    0x35
#define ICM20948_REG_GYRO_YOUT_L    0x36
#define ICM20948_REG_GYRO_ZOUT_H    0x37
#define ICM20948_REG_GYRO_ZOUT_L    0x38

/* Bank 2: gyroscope and acceleration configuration */
#define ICM20948_REG_GYRO_SMPLRT_DIV     0x00
#define ICM20948_REG_GYRO_CONFIG_1       0x01
#define ICM20948_REG_ACCEL_SMPLRT_DIV_1  0x10
#define ICM20948_REG_ACCEL_SMPLRT_DIV_2  0x11
#define ICM20948_REG_ACCEL_CONFIG        0x14

#define ICM20948_GYRO_SMPLRT_DIV_VALUE   0x07
#define ICM20948_GYRO_CONFIG_VALUE       0x33
#define ICM20948_ACCEL_SMPLRT_DIV_H      0x00
#define ICM20948_ACCEL_SMPLRT_DIV_L      0x07
#define ICM20948_ACCEL_CONFIG_VALUE      0x31

#define ICM20948_WHO_AM_I_VALUE     0xEA

uint8_t bsp_imu_WriteRegs(uint8_t add, uint8_t *buffer, uint16_t len);
uint8_t bsp_imu_ReadRegs(uint8_t add, uint8_t *buffer, uint8_t len);
uint8_t bsp_imu_readReg(uint8_t reg, uint8_t *data);
uint8_t bsp_imu_WriteReg(uint8_t add, uint8_t data);
uint8_t bsp_Select_Bank(uint8_t Bank);
uint8_t bsp_imu_CheckDevice(uint8_t *ID);
uint8_t bsp_imu_Init(void);
uint8_t bsp_imu_ReadAccel(int16_t *x, int16_t *y, int16_t *z);
uint8_t bsp_imu_ReadGyro(int16_t *x, int16_t *y, int16_t *z);

#endif
