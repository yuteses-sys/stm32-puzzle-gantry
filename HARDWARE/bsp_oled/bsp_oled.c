#include "bsp_oled.h"
#include "bsp_oled_font.h"
#include <stddef.h>

/*
 * OLED 显存缓存。
 *
 * 这个数组不是 OLED 芯片里的真实显存，而是 MCU RAM 里的“影子显存”。
 * 这样做有两个好处：
 * 1. 画点、画字符时只改 RAM，不会频繁操作 GPIO，逻辑更清楚。
 * 2. 一次性调用 BSP_OLED_Refresh() 刷新整屏，显示不容易花。
 */
uint8_t g_bsp_oled_gram[BSP_OLED_WIDTH][BSP_OLED_HEIGHT / 8U];

/* 下面这些 static 函数只是把 HAL_GPIO_WritePin 包一层，让时序代码更好读。 */
static void oled_dc_set(void)
{
    HAL_GPIO_WritePin(OLED_DC_GPIO_Port, OLED_DC_Pin, GPIO_PIN_SET);
}

static void oled_dc_clear(void)
{
    HAL_GPIO_WritePin(OLED_DC_GPIO_Port, OLED_DC_Pin, GPIO_PIN_RESET);
}

static void oled_rst_set(void)
{
    HAL_GPIO_WritePin(OLED_RST_GPIO_Port, OLED_RST_Pin, GPIO_PIN_SET);
}

static void oled_rst_clear(void)
{
    HAL_GPIO_WritePin(OLED_RST_GPIO_Port, OLED_RST_Pin, GPIO_PIN_RESET);
}

static void oled_scl_set(void)
{
    HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_SET);
}

static void oled_scl_clear(void)
{
    HAL_GPIO_WritePin(OLED_SCL_GPIO_Port, OLED_SCL_Pin, GPIO_PIN_RESET);
}

static void oled_sda_set(void)
{
    HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_SET);
}

static void oled_sda_clear(void)
{
    HAL_GPIO_WritePin(OLED_SDA_GPIO_Port, OLED_SDA_Pin, GPIO_PIN_RESET);
}

/*
 * scale 只允许 1 或 2。
 * 传入 0、1 时使用 1 倍字体；传入大于 1 时统一使用 2 倍字体。
 */
static uint8_t oled_normalize_scale(uint8_t scale)
{
    return (scale > 1U) ? 2U : 1U;
}

/* 给 BSP_OLED_ShowNumber() 使用的 10 的 n 次方小工具。 */
static uint32_t oled_pow10(uint8_t n)
{
    uint32_t result = 1U;

    while (n-- > 0U)
    {
        result *= 10U;
    }

    return result;
}

/*
 * 写 1 个字节到 OLED。
 *
 * type = BSP_OLED_CMD:
 *   DC 拉低，OLED 把 data 当成“控制命令”解释。
 *
 * type = BSP_OLED_DATA:
 *   DC 拉高，OLED 把 data 当成“像素数据”写入当前显存位置。
 *
 * 发送顺序：
 *   从最高位 bit7 开始发，发到 bit0。
 *
 * 单 bit 时序：
 *   1. SCL 拉低
 *   2. 根据当前 bit 设置 SDA
 *   3. SCL 拉高，让 OLED 采样 SDA
 */
void BSP_OLED_WriteByte(uint8_t data, uint8_t type)
{
    uint8_t i;

    /* DC 是命令/数据选择线，不参与地址选择。 */
    if (type == BSP_OLED_DATA)
    {
        oled_dc_set();
    }
    else
    {
        oled_dc_clear();
    }

    for (i = 0U; i < 8U; i++)
    {
        /* 先拉低时钟，准备改变数据线。 */
        oled_scl_clear();

        /* 每次取最高位。0x80 = 1000 0000。 */
        if ((data & 0x80U) != 0U)
        {
            oled_sda_set();
        }
        else
        {
            oled_sda_clear();
        }

        /* 拉高时钟，OLED 在这个阶段读取 SDA 上的电平。 */
        oled_scl_set();

        /* 左移 1 位，把下一位移动到 bit7。 */
        data <<= 1U;
    }

    /* 空闲时保持 DC 为数据状态，和示例工程习惯一致。 */
    oled_dc_set();
}

/*
 * 设置 OLED 后续数据写入的位置。
 *
 * OLED 128x64 一共 8 页：
 *   page 0 对应一组 8 像素高的区域
 *   page 1 对应下一组 8 像素高的区域
 *   ...
 *   page 7 对应最后一组 8 像素高的区域
 *
 * 这里发送的是 OLED 控制器内部地址命令，不是 I2C 设备地址。
 */
void BSP_OLED_SetPos(uint8_t x, uint8_t page)
{
    if (x >= BSP_OLED_WIDTH || page >= (BSP_OLED_HEIGHT / 8U))
    {
        return;
    }

    /* 0xB0~0xB7：设置页地址。 */
    BSP_OLED_WriteByte((uint8_t)(0xB0U + page), BSP_OLED_CMD);

    /* 列地址分低 4 位和高 4 位两条命令发送。 */
    BSP_OLED_WriteByte((uint8_t)(x & 0x0FU), BSP_OLED_CMD);
    BSP_OLED_WriteByte((uint8_t)(((x & 0xF0U) >> 4U) | 0x10U), BSP_OLED_CMD);
}

/*
 * 刷新整屏。
 *
 * 过程：
 * 1. 逐页设置 OLED 写入地址。
 * 2. 每页连续写 128 字节数据。
 * 3. 8 页一共写 128 * 8 = 1024 字节。
 */
void BSP_OLED_Refresh(void)
{
    uint8_t page;
    uint8_t x;

    for (page = 0U; page < (BSP_OLED_HEIGHT / 8U); page++)
    {
        /* 每刷一页，都从第 0 列开始写。 */
        BSP_OLED_SetPos(0U, page);

        for (x = 0U; x < BSP_OLED_WIDTH; x++)
        {
            BSP_OLED_WriteByte(g_bsp_oled_gram[x][page], BSP_OLED_DATA);
        }
    }
}

/* 清空 RAM 显存缓存，但不主动刷新 OLED。 */
void BSP_OLED_ClearBuffer(void)
{
    uint8_t page;
    uint8_t x;

    for (page = 0U; page < (BSP_OLED_HEIGHT / 8U); page++)
    {
        for (x = 0U; x < BSP_OLED_WIDTH; x++)
        {
            g_bsp_oled_gram[x][page] = 0x00U;
        }
    }
}

/* 清空缓存后立即刷新，因此屏幕会真正变黑。 */
void BSP_OLED_Clear(void)
{
    BSP_OLED_ClearBuffer();
    BSP_OLED_Refresh();
}

/*
 * 在显存缓存中画一个点。
 *
 * 输入坐标：
 *   x: 0~127，从左到右
 *   y: 0~63，从上到下
 *
 * 注意 page 的计算：
 * 示例工程使用 page = 7 - y / 8，这会让缓存坐标和屏幕显示方向匹配。
 * 如果你发现显示上下颠倒，优先检查这里和初始化命令 0xC0/0xC8。
 */
void BSP_OLED_DrawPoint(uint8_t x, uint8_t y, uint8_t on)
{
    uint8_t page;
    uint8_t bit;

    if (x >= BSP_OLED_WIDTH || y >= BSP_OLED_HEIGHT)
    {
        return;
    }

    page = (uint8_t)(7U - (y / 8U));
    bit = (uint8_t)(1U << (7U - (y % 8U)));

    /* on 非 0 表示置位点亮；on 为 0 表示清位熄灭。 */
    if (on != 0U)
    {
        g_bsp_oled_gram[x][page] |= bit;
    }
    else
    {
        g_bsp_oled_gram[x][page] &= (uint8_t)~bit;
    }
}

/*
 * 显示一个 ASCII 字符。
 *
 * 字库是 5x7 点阵，这里额外补 1 列空白，所以实际字符宽度是 6 列。
 * scale = 1 时字符区域约 6x8 像素。
 * scale = 2 时每个点放大成 2x2，字符区域约 12x16 像素。
 */
void BSP_OLED_ShowChar(uint8_t x, uint8_t y, char ch, uint8_t scale)
{
    uint8_t column;
    uint8_t row;
    uint8_t sx;
    uint8_t sy;
    uint8_t font_index;
    uint8_t font_column;

    scale = oled_normalize_scale(scale);

    if (ch < ' ' || ch > '~')
    {
        ch = '?';
    }

    font_index = (uint8_t)(ch - ' ');

    for (column = 0U; column < 6U; column++)
    {
        /* 第 6 列用于字符间距，不从字库取数据。 */
        font_column = (column < 5U) ? bsp_oled_font_5x7[font_index][column] : 0x00U;

        for (row = 0U; row < 8U; row++)
        {
            uint8_t pixel_on = (uint8_t)((font_column >> row) & 0x01U);

            /* scale 放大：一个字库点可以扩展成 1x1 或 2x2 像素块。 */
            for (sx = 0U; sx < scale; sx++)
            {
                for (sy = 0U; sy < scale; sy++)
                {
                    BSP_OLED_DrawPoint((uint8_t)(x + column * scale + sx),
                                       (uint8_t)(y + row * scale + sy),
                                       pixel_on);
                }
            }
        }
    }
}

/*
 * 显示字符串。
 *
 * 这个函数只负责把字符点阵写入 g_bsp_oled_gram。
 * 写完后需要调用 BSP_OLED_Refresh() 才能在屏幕上看到。
 *
 * 支持自动换行：
 * 1. 遇到 '\n' 主动换行。
 * 2. 当前行放不下下一个字符时自动换到下一行。
 */
void BSP_OLED_ShowString(uint8_t x, uint8_t y, const char *str, uint8_t scale)
{
    uint8_t char_width;

    if (str == NULL)
    {
        return;
    }

    scale = oled_normalize_scale(scale);
    char_width = (uint8_t)(6U * scale);

    while (*str != '\0')
    {
        /* 支持字符串中的换行符。 */
        if (*str == '\n')
        {
            x = 0U;
            y = (uint8_t)(y + 8U * scale);
            str++;
            continue;
        }

        /* 如果当前行剩余宽度不够显示一个字符，就自动换行。 */
        if ((uint16_t)x + char_width > BSP_OLED_WIDTH)
        {
            x = 0U;
            y = (uint8_t)(y + 8U * scale);
        }

        /* 超出屏幕底部时停止显示，避免坐标溢出。 */
        if ((uint16_t)y + (8U * scale) > BSP_OLED_HEIGHT)
        {
            return;
        }

        BSP_OLED_ShowChar(x, y, *str, scale);
        x = (uint8_t)(x + char_width);
        str++;
    }
}

/*
 * 显示无符号整数。
 *
 * number: 要显示的数字
 * len   : 固定显示宽度
 *
 * 例子：
 *   BSP_OLED_ShowNumber(0, 0, 23, 4, 1)
 *   显示效果类似 "  23"，前导 0 会被替换为空格。
 */
void BSP_OLED_ShowNumber(uint8_t x, uint8_t y, uint32_t number, uint8_t len, uint8_t scale)
{
    uint8_t i;
    uint8_t digit;
    uint8_t started = 0U;
    uint8_t char_width;

    scale = oled_normalize_scale(scale);
    char_width = (uint8_t)(6U * scale);

    if (len == 0U)
    {
        return;
    }

    for (i = 0U; i < len; i++)
    {
        /* 从最高位开始取数字。 */
        digit = (uint8_t)((number / oled_pow10((uint8_t)(len - i - 1U))) % 10U);

        /* 前导 0 显示为空格，最后一位例外，保证数字 0 能显示出来。 */
        if (started == 0U && i < (uint8_t)(len - 1U) && digit == 0U)
        {
            BSP_OLED_ShowChar((uint8_t)(x + i * char_width), y, ' ', scale);
        }
        else
        {
            started = 1U;
            BSP_OLED_ShowChar((uint8_t)(x + i * char_width), y, (char)('0' + digit), scale);
        }
    }
}

/* 开启 OLED 显示和电荷泵。 */
void BSP_OLED_DisplayOn(void)
{
    BSP_OLED_WriteByte(0x8DU, BSP_OLED_CMD);
    BSP_OLED_WriteByte(0x14U, BSP_OLED_CMD);
    BSP_OLED_WriteByte(0xAFU, BSP_OLED_CMD);
}

/* 关闭 OLED 显示和电荷泵。 */
void BSP_OLED_DisplayOff(void)
{
    BSP_OLED_WriteByte(0x8DU, BSP_OLED_CMD);
    BSP_OLED_WriteByte(0x10U, BSP_OLED_CMD);
    BSP_OLED_WriteByte(0xAEU, BSP_OLED_CMD);
}

/*
 * OLED 初始化。
 *
 * 顺序：
 * 1. 拉低 RST，延时，再拉高 RST，完成硬件复位。
 * 2. 发送 OLED 控制器初始化命令。
 * 3. 清屏。
 *
 * 这些命令主要来自示例工程，适合常见 SSD1306/兼容控制器的 128x64 OLED。
 */
void BSP_OLED_Init(void)
{
    /* 硬件复位：低电平保持一段时间，再释放。 */
    oled_rst_clear();
    HAL_Delay(100U);
    oled_rst_set();

    /* 关闭显示，后面配置完成后再打开。 */
    BSP_OLED_WriteByte(0xAEU, BSP_OLED_CMD);

    /* 设置显示时钟分频和振荡频率。 */
    BSP_OLED_WriteByte(0xD5U, BSP_OLED_CMD);
    BSP_OLED_WriteByte(0x50U, BSP_OLED_CMD);

    /* 设置驱动路数，0x3F 表示 1/64 duty，对应 64 行。 */
    BSP_OLED_WriteByte(0xA8U, BSP_OLED_CMD);
    BSP_OLED_WriteByte(0x3FU, BSP_OLED_CMD);

    /* 设置显示偏移为 0。 */
    BSP_OLED_WriteByte(0xD3U, BSP_OLED_CMD);
    BSP_OLED_WriteByte(0x00U, BSP_OLED_CMD);

    /* 设置显示起始行为 0。 */
    BSP_OLED_WriteByte(0x40U, BSP_OLED_CMD);

    /* 开启电荷泵，很多 OLED 模块需要这两条命令才能正常亮。 */
    BSP_OLED_WriteByte(0x8DU, BSP_OLED_CMD);
    BSP_OLED_WriteByte(0x14U, BSP_OLED_CMD);

    /* 设置内存地址模式为页地址模式。 */
    BSP_OLED_WriteByte(0x20U, BSP_OLED_CMD);
    BSP_OLED_WriteByte(0x02U, BSP_OLED_CMD);

    /* 段重映射。若左右反了，可以尝试把 0xA1 改为 0xA0。 */
    BSP_OLED_WriteByte(0xA1U, BSP_OLED_CMD);

    /* COM 扫描方向。若上下反了，可以尝试把 0xC0 改为 0xC8。 */
    BSP_OLED_WriteByte(0xC0U, BSP_OLED_CMD);

    /* 设置 COM 引脚硬件配置，128x64 常用 0x12。 */
    BSP_OLED_WriteByte(0xDAU, BSP_OLED_CMD);
    BSP_OLED_WriteByte(0x12U, BSP_OLED_CMD);

    /* 设置对比度，数值越大越亮。 */
    BSP_OLED_WriteByte(0x81U, BSP_OLED_CMD);
    BSP_OLED_WriteByte(0xEFU, BSP_OLED_CMD);

    /* 设置预充电周期。 */
    BSP_OLED_WriteByte(0xD9U, BSP_OLED_CMD);
    BSP_OLED_WriteByte(0xF1U, BSP_OLED_CMD);

    /* 设置 VCOMH 电压倍率。 */
    BSP_OLED_WriteByte(0xDBU, BSP_OLED_CMD);
    BSP_OLED_WriteByte(0x30U, BSP_OLED_CMD);

    /* 正常显示 RAM 内容，不强制全亮。 */
    BSP_OLED_WriteByte(0xA4U, BSP_OLED_CMD);

    /* 正常显示，不反相。若想黑白反转，可改成 0xA7。 */
    BSP_OLED_WriteByte(0xA6U, BSP_OLED_CMD);

    /* 打开显示。 */
    BSP_OLED_WriteByte(0xAFU, BSP_OLED_CMD);

    BSP_OLED_Clear();
}
