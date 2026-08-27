#include "oled.h"
#include "stdlib.h"
#include "oledfont.h"
#include "bsp_delay.h"

u8 OLED_GRAM[128][8];
/** 刷新OLED屏幕。 */
void OLED_Refresh_Gram(void)
{
    u8 i, n;
    for (i = 0; i < 8; i++) {
        OLED_WR_Byte(0xb0 + i, OLED_CMD); // 设置页地址（0~7）
        OLED_WR_Byte(0x00, OLED_CMD); // 设置显示位置—列低地址
        OLED_WR_Byte(0x10, OLED_CMD); // 设置显示位置—列高地址
        for (n = 0; n < 128; n++) {
            OLED_WR_Byte(OLED_GRAM[n][i], OLED_DATA);
        }
    }
}

void OLED_Refresh_Line(void)
{
    u8 i, n;
    for (i = 0; i < 2; i++) {
        OLED_WR_Byte(0xb0 + i, OLED_CMD); // 设置页地址（0~7）
        OLED_WR_Byte(0x00, OLED_CMD); // 设置显示位置—列低地址
        OLED_WR_Byte(0x10, OLED_CMD); // 设置显示位置—列高地址
        for (n = 0; n < 128; n++) {
            OLED_WR_Byte(OLED_GRAM[n][i], OLED_DATA);
        }
    }
}
/** 向OLED写入一个字节。 */
void OLED_WR_Byte(u8 dat, u8 cmd)
{
    u8 i;
    if (cmd) {
        OLED_RS_Set();
    } else {
        OLED_RS_Clr();
    }
    for (i = 0; i < 8; i++) {
        OLED_SCLK_Clr();
        if (dat & 0x80) {
            OLED_SDIN_Set();
        } else {
            OLED_SDIN_Clr();
        }
        OLED_SCLK_Set();
        dat <<= 1;
    }
    OLED_RS_Set();
}
/** 开启OLED显示。 */
void OLED_Display_On(void)
{
    OLED_WR_Byte(0X8D, OLED_CMD); // SET DCDC命令
    OLED_WR_Byte(0X14, OLED_CMD);
    OLED_WR_Byte(0XAF, OLED_CMD);
}
/** 关闭OLED显示。 */
void OLED_Display_Off(void)
{
    OLED_WR_Byte(0X8D, OLED_CMD); // SET DCDC命令
    OLED_WR_Byte(0X10, OLED_CMD);
    OLED_WR_Byte(0XAE, OLED_CMD);
}
/** 清屏函数,清完屏,整个屏幕是黑色的，和没点亮一样。 */
void OLED_Clear(void)
{
    u8 i, n;
    for (i = 0; i < 8; i++) {
        for (n = 0; n < 128; n++) {
            OLED_GRAM[n][i] = 0X00;
        }
    }
    OLED_Refresh_Gram(); // 更新显示
}
/** 画点。 */
void OLED_DrawPoint(u8 x, u8 y, u8 t)
{
    u8 pos, bx, temp = 0;
    if (x > 127 || y > 63) {
        return; // 超出范围了.
    }
    pos = 7 - y / 8;
    bx = y % 8;
    temp = 1 << (7 - bx);
    if (t) {
        OLED_GRAM[x][pos] |= temp;
    } else {
        OLED_GRAM[x][pos] &= ~temp;
    }
}
/** 在指定位置显示一个字符,包括部分字符。 */
void OLED_ShowChar(u8 x, u8 y, u8 chr, u8 size, u8 mode)
{
    u8 temp, t, t1;
    u8 y0 = y;
    chr = chr - ' '; // 得到偏移后的值
    for (t = 0; t < size; t++) {
        if (size == 12) {
            temp = oled_asc2_1206[chr][t]; // 调用1206字体
        } else {
            temp = oled_asc2_1608[chr][t]; // 调用1608字体
        }
        for (t1 = 0; t1 < 8; t1++) {
            if (temp & 0x80) {
                OLED_DrawPoint(x, y, mode);
            } else {
                OLED_DrawPoint(x, y, !mode);
            }
            temp <<= 1;
            y++;
            if ((y - y0) == size) {
                y = y0;
                x++;
                break;
            }
        }
    }
}
/** 求m的n次方的函数。 */
u32 oled_pow(u8 m, u8 n)
{
    u32 result = 1;
    while (n--) {
        result *= m;
    }
    return result;
}

/** 显示2个数字。 */
void OLED_ShowNumber(u8 x, u8 y, u32 num, u8 len, u8 size)
{
    u8 t, temp;
    u8 enshow = 0;
    for (t = 0; t < len; t++) {
        temp = (num / oled_pow(10, len - t - 1)) % 10;
        if (enshow == 0 && t < (len - 1)) {
            if (temp == 0) {
                OLED_ShowChar(x + (size / 2) * t, y, ' ', size, 1);
                continue;
            } else {
                enshow = 1;
            }
        }
        OLED_ShowChar(x + (size / 2) * t, y, temp + '0', size, 1);
    }
}
/** 显示字符串。 */
void OLED_ShowString(u8 x, u8 y, const char *p)
{
#define MAX_CHAR_POSX 122
#define MAX_CHAR_POSY 58
    while (*p != '\0') {
        if (x > MAX_CHAR_POSX) {
            x = 0;
            y += 16;
        }
        if (y > MAX_CHAR_POSY) {
            y = x = 0;
            OLED_Clear();
        }
        OLED_ShowChar(x, y, (u8) * p, 12, 1);
        x += 8;
        p++;
    }
}

void OLED_ShowString16(u8 x, u8 y, const char *p)
{
#define MAX_CHAR_POSX 122
#define MAX_CHAR_POSY 58
    while (*p != '\0') {
        if (x > MAX_CHAR_POSX) {
            x = 0;
            y += 16;
        }
        if (y > MAX_CHAR_POSY) {
            y = x = 0;
            OLED_Clear();
        }
        OLED_ShowChar(x, y, (u8) * p, 16, 1);
        x += 8;
        p++;
    }
}
/** 初始化OLED。 */
void OLED_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOD_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_11 | GPIO_PIN_12 | GPIO_PIN_13 | GPIO_PIN_14;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOD, &gpio);

    OLED_RST_Clr();
    BSP_DelayMs(100);
    OLED_RST_Set();

    OLED_WR_Byte(0xAE, OLED_CMD); // 关闭显示
    OLED_WR_Byte(0xD5, OLED_CMD); // 设置时钟分频因子,震荡频率
    OLED_WR_Byte(80, OLED_CMD); // [3:0],分频因子;[7:4],震荡频率
    OLED_WR_Byte(0xA8, OLED_CMD); // 设置驱动路数
    OLED_WR_Byte(0X3F, OLED_CMD); // 默认0X3F(1/64)
    OLED_WR_Byte(0xD3, OLED_CMD); // 设置显示偏移
    OLED_WR_Byte(0X00, OLED_CMD); // 默认为0

    OLED_WR_Byte(0x40, OLED_CMD); // 设置显示开始行 [5:0],行数

    OLED_WR_Byte(0x8D, OLED_CMD); // 电荷泵设置
    OLED_WR_Byte(0x14, OLED_CMD); // bit2，开启/关闭
    OLED_WR_Byte(0x20, OLED_CMD); // 设置内存地址模式
    OLED_WR_Byte(0x02, OLED_CMD); // [1:0],00，列地址模式;01，行地址模式;10,页地址模式;默认10;
    OLED_WR_Byte(0xA1, OLED_CMD); // 段重定义设置,bit0:0,0->0;1,0->127;
    OLED_WR_Byte(0xC0, OLED_CMD); // 设置COM扫描方向;bit3:0,普通模式;1,重定义模式 COM[N-1]->COM0;N:驱动路数
    OLED_WR_Byte(0xDA, OLED_CMD); // 设置COM硬件引脚配置
    OLED_WR_Byte(0x12, OLED_CMD); // [5:4]配置

    OLED_WR_Byte(0x81, OLED_CMD); // 对比度设置
    OLED_WR_Byte(0xEF, OLED_CMD); // 1~255;默认0X7F (亮度设置,越大越亮)
    OLED_WR_Byte(0xD9, OLED_CMD); // 设置预充电周期
    OLED_WR_Byte(0xf1, OLED_CMD);
    OLED_WR_Byte(0xDB, OLED_CMD); // 设置VCOMH 电压倍率
    OLED_WR_Byte(0x30, OLED_CMD);

    OLED_WR_Byte(0xA4, OLED_CMD); // 全局显示开启;bit0:1,开启;0,关闭;(白屏/黑屏)
    OLED_WR_Byte(0xA6, OLED_CMD); // 设置显示方式;bit0:1,反相显示;0,正常显示
    OLED_WR_Byte(0xAF, OLED_CMD); // 开启显示
    OLED_Clear();
}

/** 显示汉字。 */
//{
// font_height最大值为32，这张屏只有8个页（行），每页4个位
//	 {
// font_width最大值为128，屏幕只有这么大
//			{
//			}
//	 }
//}

/** 显示汉字。 */
void OLED_ShowFont16(u8 x, u8 y, u8 *s)
{
    u8 i, j, k, tmp;
    u16 num;
    num = sizeof(cfont16) / sizeof(Chinese_GB16);
    for (i = 0; i < num; i++) {
        if ((cfont16[i].Index[0] == *s) && (cfont16[i].Index[1] == *(s + 1))) {
            for (j = 0; j < 32; j++) {
                tmp = cfont16[i].Msk[j];
                for (k = 0; k < 8; k++) {
                    if (tmp & (0x80 >> k)) {
                        OLED_DrawPoint(x + (j % 2) * 8 + k, y + j / 2, 1);
                    } else {
                        OLED_DrawPoint(x + (j % 2) * 8 + k, y + j / 2, 0);
                    }
                }
            }
            break;
        }
    }
}
/** 显示汉字。 */
void OLED_ShowCHinese(u8 x, u8 y, u8 *str)
{
    while (*str != '\0') {
        OLED_ShowFont16(x, y, str);
        x += 16;
        if (x > OLED_Width - 16) {
            x = 0;
            y += 16;
        }
        str += 2;
    }
}

/** 显示汉字。 */
void OLED_ShowFont12(u8 x, u8 y, u8 *s)
{
    u8 i, j, k, tmp;
    u16 num;
    num = sizeof(cfont12) / sizeof(Chinese_GB12);
    for (i = 0; i < num; i++) {
        if ((cfont12[i].Index_12[0] == *s) && (cfont12[i].Index_12[1] == *(s + 1))) {
            for (j = 0; j < 24; j++) {
                tmp = cfont12[i].Msk_12[j];
                for (k = 0; k < 8; k++) {
                    if (tmp & (0x80 >> k)) {
                        OLED_DrawPoint(x + (j % 2) * 8 + k, y + j / 2, 1);
                    } else {
                        OLED_DrawPoint(x + (j % 2) * 8 + k, y + j / 2, 0);
                    }
                }
            }
            break;
        }
    }
}
/** 显示汉字。 */
void OLED_ShowCHinese12(u8 x, u8 y, u8 *str)
{
    while (*str != '\0') {
        OLED_ShowFont12(x, y, str);
        x += 12;
        if (x > OLED_Width - 12) {
            x = 0;
            y += 12;
        }
        str += 2;
    }
}

/** 设置汉字在屏幕上显示的坐标（位置）。 */
//{
//}

// OLED显示电位器函数
void OLED_Show_POT(void)
{
    u8 i;
    for (i = 0; i < 128; i++) {
        if (i < (POT_val / 16)) {
            OLED_DrawPoint_Shu(i, 0, 1);
        } else {
            OLED_DrawPoint_Shu(i, 0, 0);
        }
    }
}

// OLED显示CCD函数
void OLED_Show_CCD(void)
{
    u8 i, t;
    for (i = 0; i < 128; i++) {
        if (ADV[i] < CCD_Threshold) {
            t = 1;
        } else {
            t = 0;
        }
        OLED_DrawPoint_Shu(i, 0, t);
    }
}

// OLED显示CCD画点函数
void OLED_DrawPoint_Shu(u8 x, u8 y, u8 t)
{
    u8 i = 0;
    OLED_DrawPoint(x, y, t);
    OLED_DrawPoint(x, y, t);
    for (i = 0; i < 8; i++) {
        OLED_DrawPoint(x, y + i, t);
    }
}

/** 设置汉字在屏幕上显示的坐标（位置）。 */
void OLED_Set_Pos(unsigned char x, unsigned char y)
{
    OLED_WR_Byte(0xb0 + y, OLED_CMD);
    OLED_WR_Byte(((x & 0xf0) >> 4) | 0x10, OLED_CMD);
    OLED_WR_Byte((x & 0x0f), OLED_CMD);
}

// 浮点数分解
int * FenJie_float(const float fudian)
{
    static int tmp[3];
    float temp;
    temp = fudian;
    if (temp < 0) {
        temp = -temp, tmp[2] = -1;
    } else {
        tmp[2] = 1;
    }

    tmp[0] = (int)temp; // 获取整数部分
    tmp[1] = (temp - tmp[0]) * 1000; // 小数部分
    return tmp;
}

/** 在指定坐标显示浮点数，并分别限制整数位和小数位宽度。 */
// 返回值：无
void oled_showfloat(const float needtoshow, u8 show_x, u8 show_y, u8 zs_num, u8 xs_num)
{
    static int *p;
    p = FenJie_float(needtoshow);
    // 符号位显示
    if (p[2] > 0) {
        OLED_ShowChar(show_x, show_y, '+', 12, 1);
    } else {
        OLED_ShowChar(show_x, show_y, '-', 12, 1);
    }
    // 整数部分
    OLED_ShowNumber(show_x + 8, show_y, p[0], zs_num, 12);
    // 小数点
    OLED_ShowChar(show_x + 6 + 8 * zs_num, show_y, '.', 12, 1);
    // 小数部分
    if (p[1] < 100) { // 需要补零
        if (xs_num == 3) {
            OLED_ShowNumber(show_x + 12 + 8 * zs_num, show_y, 0, 1, 12); // 补第一个0
            if (p[1] >= 10) {
                OLED_ShowNumber(show_x + 18 + 8 * zs_num, show_y, p[1], 2, 12); // 后两位不需要补0
            } else {
                OLED_ShowNumber(show_x + 18 + 8 * zs_num, show_y, 0, 1, 12), // 补第二个0
                OLED_ShowNumber(show_x + 24 + 8 * zs_num, show_y, p[1], 1, 12);
            }
        } else {
            if (p[1] >= 0 && p[1] < 100) {
                OLED_ShowNumber(show_x + 12 + 8 * zs_num, show_y, 0, 1, 12); // 补第一个0
                OLED_ShowNumber(show_x + 18 + 8 * zs_num, show_y, p[1] / 10, 1, 12);
            }
        }
    } else {
        if (xs_num == 3) {
            OLED_ShowNumber(show_x + 12 + 8 * zs_num, show_y, p[1], 3, 12);
        } else {
            OLED_ShowNumber(show_x + 12 + 8 * zs_num, show_y, p[1] / 10, 2, 12);
        }
    }
}

// 画图函数
void OLED_DrawBMP(unsigned char x0, unsigned char y0, unsigned char x1, unsigned char y1, const unsigned char BMP[])
{
    unsigned int j = 0; // 定义变量
    unsigned char x, y; // 定义变量

    if (y1 % 8 == 0) {
        y = y1 / 8; // 判断终止页是否为8的整数倍
    } else {
        y = y1 / 8 + 1;
    }

    for (y = y0; y < y1; y++) { // 从起始页开始，画到终止页
        OLED_Set_Pos(x0, y); // 在页的起始列开始画
        for (x = x0; x < x1; x++) { // 画x1 - x0 列
            OLED_WR_Byte(BMP[j++], OLED_DATA); // 画图片的点
        }
    }
}

const unsigned char gImage_usb_bmp[] = { /* 0X72,0X01,0X00,0X40,0X00,0X3F, */
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0XC0, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60,
    0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0XE0, 0X80,
    0X80, 0X80, 0X80, 0X80, 0X80, 0X80, 0X80, 0X80, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0XE0, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0X60, 0XF8, 0X08,
    0X0C, 0X0C, 0X0C, 0XFF, 0X00, 0X00, 0XC0, 0XC0, 0X80, 0X80, 0X80, 0X80, 0XC0, 0XE0, 0XB0, 0X98,
    0X88, 0X88, 0X88, 0X9C, 0X9C, 0X9C, 0X80, 0X80, 0XC0, 0XC0, 0X80, 0X80, 0X00, 0X00, 0XFF, 0X01,
    0X01, 0X3D, 0X25, 0X25, 0X3D, 0X01, 0XFF, 0XFF, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X07, 0X08,
    0X08, 0X08, 0X08, 0XFF, 0X00, 0X00, 0X01, 0X01, 0X00, 0X00, 0X00, 0X01, 0X03, 0X06, 0X0C, 0X0C,
    0X0C, 0X0C, 0X0C, 0X0C, 0X00, 0X00, 0X00, 0X02, 0X01, 0X01, 0X00, 0X00, 0X00, 0X00, 0XFF, 0X40,
    0X40, 0X5E, 0X52, 0X52, 0X5E, 0X40, 0X7F, 0X7F, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X01, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03,
    0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X03, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
    0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00, 0X00,
};
