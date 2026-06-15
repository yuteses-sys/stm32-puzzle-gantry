#include "bsp_imu.h"
#include "soft_i2c.h"

uint8_t bsp_imu_WriteRegs(uint8_t add, uint8_t *buffer, uint16_t len)
{
    if ((buffer == NULL) || (len == 0U))
    {
        return 1U;
    }

    soft_i2c_start();

    if (soft_i2c_writebyte(ICM20948_ADDR_WRITE) != 0U)
    {
        soft_i2c_stop();
        return 1U;
    }

    if (soft_i2c_writebyte(add) != 0U)
    {
        soft_i2c_stop();
        return 1U;
    }

    for(uint16_t i = 0U; i < len; i++)
    {
        if (soft_i2c_writebyte(buffer[i]) != 0U)
        {
            soft_i2c_stop();
            return 1U;
        }
    }

    soft_i2c_stop();

    return 0U;
}

uint8_t bsp_imu_ReadRegs(uint8_t add, uint8_t *buffer, uint8_t len)
{
    if ((buffer == NULL) || (len == 0U))
    {
        return 1U;
    }

    soft_i2c_start();

    if (soft_i2c_writebyte(ICM20948_ADDR_WRITE) != 0U)
    {
        soft_i2c_stop();
        return 1U;
    }

    if (soft_i2c_writebyte(add) != 0U)
    {
        soft_i2c_stop();
        return 1U;
    }

    soft_i2c_start();

    if (soft_i2c_writebyte(ICM20948_ADDR_READ) != 0U)
    {
        soft_i2c_stop();
        return 1U;
    }

    for(uint8_t i = 0U; i < len; i++)
    {
        buffer[i] = soft_i2c_readbyte();
        if ((i + 1U) < len)
        {
            soft_i2c_sendAck(0);
        }
        else
        {
            soft_i2c_sendAck(1);
        }
    }
    soft_i2c_stop();

    return 0U;
}

uint8_t bsp_imu_readReg(uint8_t reg, uint8_t *data)
{
    return bsp_imu_ReadRegs(reg, data, 1U);
}

uint8_t bsp_imu_WriteReg(uint8_t add, uint8_t data)
{
    return bsp_imu_WriteRegs(add, &data, 1U);
}

uint8_t bsp_Select_Bank(uint8_t Bank)
{
    if ((Bank != ICM20948_BANK_0) &&
        (Bank != ICM20948_BANK_1) &&
        (Bank != ICM20948_BANK_2) &&
        (Bank != ICM20948_BANK_3))
    {
        return 1U;
    }

    return bsp_imu_WriteReg(ICM20948_REG_BANK_SEL, Bank);
}

uint8_t bsp_imu_CheckDevice(uint8_t *ID)
{
    return bsp_imu_readReg(ICM20948_REG_WHO_AM_I, ID);
}

uint8_t bsp_imu_Init(void)
{
    if (bsp_Select_Bank(ICM20948_BANK_0) != 0U)
    {
        return 1U;
    }

    if (bsp_imu_WriteReg(ICM20948_REG_PWR_MGMT_1,
                         ICM20948_PWR_DEVICE_RESET) != 0U)
    {
        return 1U;
    }

    HAL_Delay(100U);

    if (bsp_Select_Bank(ICM20948_BANK_0) != 0U)
    {
        return 1U;
    }

    if (bsp_imu_WriteReg(ICM20948_REG_PWR_MGMT_1,
                         ICM20948_PWR_CLK_AUTO) != 0U)
    {
        return 1U;
    }

    if (bsp_imu_WriteReg(ICM20948_REG_PWR_MGMT_2,
                         ICM20948_PWR_ENABLE_ALL) != 0U)
    {
        return 1U;
    }

    HAL_Delay(10U);

    if (bsp_Select_Bank(ICM20948_BANK_2) != 0U)
    {
        return 1U;
    }

    if (bsp_imu_WriteReg(ICM20948_REG_GYRO_SMPLRT_DIV,
                         ICM20948_GYRO_SMPLRT_DIV_VALUE) != 0U)
    {
        return 1U;
    }

    if (bsp_imu_WriteReg(ICM20948_REG_GYRO_CONFIG_1,
                         ICM20948_GYRO_CONFIG_VALUE) != 0U)
    {
        return 1U;
    }

    if (bsp_imu_WriteReg(ICM20948_REG_ACCEL_SMPLRT_DIV_1,
                         ICM20948_ACCEL_SMPLRT_DIV_H) != 0U)
    {
        return 1U;
    }

    if (bsp_imu_WriteReg(ICM20948_REG_ACCEL_SMPLRT_DIV_2,
                         ICM20948_ACCEL_SMPLRT_DIV_L) != 0U)
    {
        return 1U;
    }

    if (bsp_imu_WriteReg(ICM20948_REG_ACCEL_CONFIG,
                         ICM20948_ACCEL_CONFIG_VALUE) != 0U)
    {
        return 1U;
    }

    return bsp_Select_Bank(ICM20948_BANK_0);
}

uint8_t bsp_imu_ReadAccel(int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t buffer[6];

    if ((x == NULL) || (y == NULL) || (z == NULL))
    {
        return 1U;
    }

    if (bsp_Select_Bank(ICM20948_BANK_0) != 0U)
    {
        return 1U;
    }

    if (bsp_imu_ReadRegs(ICM20948_REG_ACCEL_XOUT_H, buffer, 6U) != 0U)
    {
        return 1U;
    }

    *x = (int16_t)(((uint16_t)buffer[0] << 8) | buffer[1]);
    *y = (int16_t)(((uint16_t)buffer[2] << 8) | buffer[3]);
    *z = (int16_t)(((uint16_t)buffer[4] << 8) | buffer[5]);

    return 0U;
}

uint8_t bsp_imu_ReadGyro(int16_t *x, int16_t *y, int16_t *z)
{
    uint8_t buffer[6];

    if ((x == NULL) || (y == NULL) || (z == NULL))
    {
        return 1U;
    }

    if (bsp_Select_Bank(ICM20948_BANK_0) != 0U)
    {
        return 1U;
    }

    if (bsp_imu_ReadRegs(ICM20948_REG_GYRO_XOUT_H, buffer, 6U) != 0U)
    {
        return 1U;
    }

    *x = (int16_t)(((uint16_t)buffer[0] << 8) | buffer[1]);
    *y = (int16_t)(((uint16_t)buffer[2] << 8) | buffer[3]);
    *z = (int16_t)(((uint16_t)buffer[4] << 8) | buffer[5]);

    return 0U;
}
