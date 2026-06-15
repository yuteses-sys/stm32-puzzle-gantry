#include "soft_i2c.h"

#define SDA_H()     HAL_GPIO_WritePin(GPIOx, GPIO_Pin_SDA, GPIO_PIN_SET)
#define SDA_L()     HAL_GPIO_WritePin(GPIOx, GPIO_Pin_SDA, GPIO_PIN_RESET)

#define SCL_H()     HAL_GPIO_WritePin(GPIOx, GPIO_Pin_SCL, GPIO_PIN_SET)
#define SCL_L()     HAL_GPIO_WritePin(GPIOx, GPIO_Pin_SCL, GPIO_PIN_RESET)

#define SDA_READ()  HAL_GPIO_ReadPin(GPIOx, GPIO_Pin_SDA)

static uint8_t soft_i2c_waitAck(void);

static void SoftI2C_Delay(void)
{
    volatile uint16_t i;

    for (i = 0; i < 50; i++)
    {
        __NOP();
    }
}

static void soft_i2c_Init(void)
{   
    SDA_H();
    SCL_H();

    SoftI2C_Delay();
}

void soft_i2c_start(void)
{
    soft_i2c_Init();
    SDA_L();
    SoftI2C_Delay();
    SCL_L();
}

void soft_i2c_stop(void)
{
    SCL_L();
    SDA_L();
    SoftI2C_Delay();

    SCL_H();
    SoftI2C_Delay();
    SDA_H();
    SoftI2C_Delay();

}

uint8_t soft_i2c_writebyte(uint8_t addr)
{   
    for(uint8_t i = 0U; i < 8U; i++)
    {
        SCL_L();
        if(addr & 0x80)
        {
            SDA_H();
        }
        else
        {
            SDA_L();
        }
        SoftI2C_Delay();

        SCL_H();
        SoftI2C_Delay();

        SCL_L();
        SoftI2C_Delay();
        addr = addr << 1;
    }

    return soft_i2c_waitAck();
}

uint8_t soft_i2c_readbyte(void)
{
    uint8_t Byte = 0;

    SDA_H(); 

    for(uint8_t i = 0U; i < 8U; i++)
    {
        Byte = Byte << 1;
        SCL_H();
        SoftI2C_Delay();
        if(SDA_READ())
        {
            Byte |= 1;
            SCL_L();
            SoftI2C_Delay();
        }
        else
        {
            Byte |= 0;
            SCL_L();
            SoftI2C_Delay();
        }
    }
    return Byte;
}

void soft_i2c_sendAck(uint8_t ack)
{
    SCL_L();

    if(ack == 0)
    {
        SDA_L();
    }
    else
    {
        SDA_H();
    }

    SoftI2C_Delay();
    SCL_H();
    SoftI2C_Delay();
    SCL_L();
    SDA_H();
    SoftI2C_Delay();
}

uint8_t soft_i2c_waitAck(void)
{
    SCL_L();
    SDA_H();
    SoftI2C_Delay();

    SCL_H();
    SoftI2C_Delay();

    if(SDA_READ() == GPIO_PIN_RESET)
    {
        SCL_L();          // 完成第 9 个时钟周期
        SoftI2C_Delay();

        return 0;
        //返回ACK
    }
    else
    {
        SCL_L();          // 完成第 9 个时钟周期
        SoftI2C_Delay();

        return 1;
        //返回NACK
    }
}

