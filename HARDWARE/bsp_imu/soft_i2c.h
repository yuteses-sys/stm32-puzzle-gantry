#ifndef SOFT_I2C_H
#define SOFT_I2C_H

#include "main.h"
#include <stdint.h>

#define  GPIOx              GPIOB
#define  GPIO_Pin_SCL       GPIO_PIN_10
#define  GPIO_Pin_SDA       GPIO_PIN_11

void soft_i2c_start(void);
void soft_i2c_stop(void);
uint8_t soft_i2c_writebyte(uint8_t addr);
uint8_t soft_i2c_readbyte(void);
void soft_i2c_sendAck(uint8_t ack);

#endif
