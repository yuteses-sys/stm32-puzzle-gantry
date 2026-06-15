#ifndef BSP_OLED_H
#define BSP_OLED_H

#include "main.h"

/*
 * OLED BSP(Board Support Package, 板级支持包)
 *
 * 本驱动适配 128x64 OLED，使用 4 个 GPIO 模拟串行时序：
 *   OLED_DC  : 数据/命令选择线，0 表示命令，1 表示显示数据
 *   OLED_RST : OLED 复位线，低电平复位
 *   OLED_SDA : 串行数据线，每次输出 1 bit
 *   OLED_SCL : 串行时钟线，OLED 在时钟跳变时读取 SDA
 *
 * 注意：
 * 1. 这里不是硬件 I2C，也不是硬件 SPI。
 * 2. 不需要配置 I2C 外设地址。
 * 3. “地址”指 OLED 内部显存的页地址和列地址。
 */
#define BSP_OLED_WIDTH   128U
#define BSP_OLED_HEIGHT   64U

/* BSP_OLED_WriteByte() 的 type 参数，用来控制 DC 引脚电平。 */
#define BSP_OLED_CMD       0U
#define BSP_OLED_DATA      1U

/*
 * OLED 显存缓存。
 *
 * 屏幕是 128 列 x 64 行。
 * OLED 控制器按 page(页)管理显存，1 页 = 8 个纵向像素。
 * 所以 64 行 = 8 页，缓存组织成 [128列][8页]。
 *
 * 画点、写字符时先改这个缓存；调用 BSP_OLED_Refresh() 后才真正写入屏幕。
 */
extern uint8_t g_bsp_oled_gram[BSP_OLED_WIDTH][BSP_OLED_HEIGHT / 8U];

/* 初始化 OLED 控制器，包含复位、发送初始化命令、清屏。 */
void BSP_OLED_Init(void);

/* 打开/关闭 OLED 显示，不清空显存。 */
void BSP_OLED_DisplayOn(void);
void BSP_OLED_DisplayOff(void);

/* 底层写 1 字节。type = BSP_OLED_CMD 写命令，type = BSP_OLED_DATA 写像素数据。 */
void BSP_OLED_WriteByte(uint8_t data, uint8_t type);

/* 设置 OLED 内部写入位置：x 是列地址，page 是页地址 0~7。 */
void BSP_OLED_SetPos(uint8_t x, uint8_t page);

/* 只清 RAM 缓存，不立即刷新屏幕。 */
void BSP_OLED_ClearBuffer(void);

/* 清缓存并刷新屏幕，相当于真正清屏。 */
void BSP_OLED_Clear(void);

/* 把 g_bsp_oled_gram 的 1024 字节内容刷到 OLED。 */
void BSP_OLED_Refresh(void);

/* 在缓存中画点，on=1 点亮，on=0 熄灭。 */
void BSP_OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t on);

/* 显示单个 ASCII 字符。scale=1 为小字，scale=2 为放大 2 倍。 */
void BSP_OLED_ShowChar(uint8_t x, uint8_t y, char ch, uint8_t scale);

/* 显示 ASCII 字符串。支持 '\n' 换行。 */
void BSP_OLED_ShowString(uint8_t x, uint8_t y, const char *str, uint8_t scale);

/* 按固定长度显示无符号整数，前导 0 会显示为空格。 */
void BSP_OLED_ShowNumber(uint8_t x, uint8_t y, uint32_t number, uint8_t len, uint8_t scale);

#endif
