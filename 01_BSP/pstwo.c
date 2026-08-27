#include "pstwo.h"

u8 usb_ps2_ready = 0;

#define DELAY_TIME  BSP_DelayUs(5);
// 按键值读取，零时存储
u16 Handkey;
// 开始命令。请求数据
u8 Comd[2] = {0x01, 0x42};
// 数据存储数组
u8 Data[9] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};

u16 MASK[] = {
    PSB_SELECT,
    PSB_L3,
    PSB_R3,
    PSB_START,
    PSB_PAD_UP,
    PSB_PAD_RIGHT,
    PSB_PAD_DOWN,
    PSB_PAD_LEFT,
    PSB_L2,
    PSB_R2,
    PSB_L1,
    PSB_R1,
    PSB_GREEN,
    PSB_RED,
    PSB_BLUE,
    PSB_PINK
}; // 按键值与按键名
/** PS2手柄任务。 */
void pstwo_task(void *pvParameters)
{
    u32 lastWakeTime = xTaskGetTickCount();
    while (1) {
        // 此任务以100Hz的频率运行
        vTaskDelayUntil(&lastWakeTime, F2T(RATE_100_HZ));
        if (SysVal.HardWare_Ver == V1_0) { // 旧款ps2手柄读取
            PS2_Read();
        } else if ( SysVal.HardWare_Ver == V1_1 ) {
            vTaskDelete(NULL); // 新款usb接口ps2手柄不在此任务执行
        }
    }
}

#include "bsp_ps2.h"
#include "usbh_def.h"
extern USBH_StatusTypeDef USBH_HID_PS2_Decode(USBH_HandleTypeDef *phost);

void PS2Control_Set(void)
{
    usb_ps2_ready = 1;
}

void PS2Control_Reset(void)
{
    usb_ps2_ready = 0;
    PS2_LX = 128;
    PS2_LY = 128;
    PS2_RX = 128;
    PS2_RY = 128;
    PS2_ON_Flag = 0;
    Move_X = 0, Move_Y = 0, Move_Z = 0;
    PS2_KEY = 0;
}

void USBH_HID_EventCallback(USBH_HandleTypeDef *phost)
{
    static int Strat = 0;

    // PS2数据数据解码
    USBH_HID_PS2_Decode(phost);

    // ps2手柄信息
    extern PS2INFO_t ps2_info;
    PS2INFO_t *ps2 = &ps2_info;

    if ( usb_ps2_ready == 1 ) {
        // 手柄数据读取
        PS2_LX = ps2->LX;
        PS2_LY = ps2->LY;
        PS2_RX = ps2->RX;
        PS2_RY = ps2->RY;
        if (ps2->getKeyState(PS2KEY_L2)) {
            PS2_KEY = 9;
        } else if (ps2->getKeyState(PS2KEY_L1)) {
            PS2_KEY = 11;
        } else {
            PS2_KEY = 0;
        }
        // 手柄上的Start按键被按下
        if ( ps2->getKeyState(PS2KEY_START) && PS2_ON_Flag == 0 ) {
            Strat = 1;
        }
        // Start按键被按下后，需要推下右边前进杆，才可以正式PS2控制小车
        if (Strat && (PS2_LY < 118) && PS2_ON_Flag == 0 && SysVal.Time_count >= CONTROL_DELAY) {
            PS2_ON_Flag = 1, APP_ON_Flag = 0, Mode = PS2_Control_Mode;
        }
    } else {
        if (PS2_ON_Flag == 1) {
            PS2_ON_Flag = 0;
            Move_X = 0, Move_Y = 0, Move_Z = 0; // 控制时热插拔,清空目标速度
        }
        PS2_RX = 128;
        PS2_RY = 128;
        PS2_LX = 128;
        PS2_LY = 128;
        PS2_KEY = 0;
        Strat = 0;
    }
}

// 注：以下标准PS2接口函数已弃用,目前使用usb接口PS2函数

/** PS2手柄初始化。 */
void PS2_Init(void)
{
    GPIO_InitTypeDef gpio = {0};
    __HAL_RCC_GPIOE_CLK_ENABLE();
    gpio.Pin = GPIO_PIN_15;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLDOWN;
    gpio.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOE, &gpio);
    gpio.Pin = GPIO_PIN_8 | GPIO_PIN_10 | GPIO_PIN_12;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOE, &gpio);
}
/** 读取PS2手柄的控制量。 */
int Strat = 0;
void PS2_Read(void)
{
    // 读取按键键值
    PS2_KEY = PS2_DataKey();
    // 读取左边遥感X轴方向的模拟量
    PS2_LX = PS2_AnologData(PSS_LX);
    // 读取左边遥感Y轴方向的模拟量
    PS2_LY = PS2_AnologData(PSS_LY);
    // 读取右边遥感X轴方向的模拟量
    PS2_RX = PS2_AnologData(PSS_RX);
    // 读取右边遥感Y轴方向的模拟量
    PS2_RY = PS2_AnologData(PSS_RY);

    // 如果PS2手柄没有接入时摇杆的数据为0 0 0 0，读取的按键值为1，利用这个特性定义为手柄没接入，小车不能行动
    if ((PS2_LX == 0) && (PS2_LY == 0) && (PS2_RX == 0) && (PS2_RY == 0) && (PS2_KEY == 1)) {
        PS2_RX = 128;
        PS2_RY = 128;
        PS2_LX = 128;
        PS2_LY = 128;
        PS2_KEY = 0;
        PS2_ON_Flag = 0;
    }

    if (PS2_KEY == 4 && PS2_ON_Flag == 0) {
        // 手柄上的Start按键被按下
        Strat = 1;
    }

    if (Strat && (PS2_LY < 118) && PS2_ON_Flag == 0 && SysVal.Time_count >= CONTROL_DELAY) {
        // Start按键被按下后，需要推下右边前进杆，才可以正式PS2控制小车
        PS2_ON_Flag = 1, APP_ON_Flag = 0;
    }
}
/** 向手柄发送命令。 */
void PS2_Cmd(u8 CMD)
{
    volatile u16 ref = 0x01;
    Data[1] = 0;
    for (ref = 0x01; ref < 0x0100; ref <<= 1) {
        if (ref & CMD) {
            DO_H; // 输出一位控制位
        } else {
            DO_L;
        }

        CLK_H; // 时钟拉高
        DELAY_TIME;
        CLK_L;
        DELAY_TIME;
        CLK_H;
        if (DI) {
            Data[1] = ref | Data[1];
        }
    }
    BSP_DelayUs(16);
}
/** 判断是否为红灯模式,0x41=模拟绿灯，0x73=模拟红灯。 */
u8 PS2_RedLight(void)
{
    CS_L;
    PS2_Cmd(Comd[0]); // 开始命令
    PS2_Cmd(Comd[1]); // 请求数据
    CS_H;
    if ( Data[1] == 0X73) {
        return 0;
    } else {
        return 1;
    }
}
/** 读取手柄数据。 */
void PS2_ReadData(void)
{
    volatile u8 byte = 0;
    volatile u16 ref = 0x01;
    CS_L;
    PS2_Cmd(Comd[0]); // 开始命令
    PS2_Cmd(Comd[1]); // 请求数据
    for (byte = 2; byte < 9; byte++) { // 开始接受数据
        for (ref = 0x01; ref < 0x100; ref <<= 1) {
            CLK_H;
            DELAY_TIME;
            CLK_L;
            DELAY_TIME;
            CLK_H;
            if (DI) {
                Data[byte] = ref | Data[byte];
            }
        }
        BSP_DelayUs(16);
    }
    CS_H;
}
/** 对读出来的PS2的数据进行处理,只处理按键部分。 */
u8 PS2_DataKey()
{
    u8 index;

    PS2_ClearData();
    PS2_ReadData();

    Handkey = (Data[4] << 8) | Data[3]; // 这是16个按键，按下为0，未按下为1
    for (index = 0; index < 16; index++) {
        if ((Handkey & (1 << (MASK[index] - 1))) == 0) {
            return index + 1;
        }
    }
    return 0; // 没有任何按键按下
}
/** 得到一个摇杆的模拟量。 */
u8 PS2_AnologData(u8 button)
{
    return Data[button];
}
/** 清除数据缓冲区。 */
void PS2_ClearData()
{
    u8 a;
    for (a = 0; a < 9; a++) {
        Data[a] = 0x00;
    }
}
/** 手柄震动函数。 */
void PS2_Vibration(u8 motor1, u8 motor2)
{
    CS_L;
    BSP_DelayUs(16);
    PS2_Cmd(0x01); // 开始命令
    PS2_Cmd(0x42); // 请求数据
    PS2_Cmd(0X00);
    PS2_Cmd(motor1);
    PS2_Cmd(motor2);
    PS2_Cmd(0X00);
    PS2_Cmd(0X00);
    PS2_Cmd(0X00);
    PS2_Cmd(0X00);
    CS_H;
    BSP_DelayUs(16);
}
/** 短按。 */
void PS2_ShortPoll(void)
{
    CS_L;
    BSP_DelayUs(16);
    PS2_Cmd(0x01);
    PS2_Cmd(0x42);
    PS2_Cmd(0X00);
    PS2_Cmd(0x00);
    PS2_Cmd(0x00);
    CS_H;
    BSP_DelayUs(16);
}
/** 进入配置。 */
void PS2_EnterConfing(void)
{
    CS_L;
    BSP_DelayUs(16);
    PS2_Cmd(0x01);
    PS2_Cmd(0x43);
    PS2_Cmd(0X00);
    PS2_Cmd(0x01);
    PS2_Cmd(0x00);
    PS2_Cmd(0X00);
    PS2_Cmd(0X00);
    PS2_Cmd(0X00);
    PS2_Cmd(0X00);
    CS_H;
    BSP_DelayUs(16);
}
/** 发送模式设置。 */
void PS2_TurnOnAnalogMode(void)
{
    CS_L;
    PS2_Cmd(0x01);
    PS2_Cmd(0x44);
    PS2_Cmd(0X00);
    PS2_Cmd(0x01); // analog=0x01;digital=0x00  Software Settings send mode 软件设置发送模式
    PS2_Cmd(0x03); // 0x03锁存设置，即不可通过按键“MODE”设置模式。
    // 0xEE不锁存软件设置，可通过按键“MODE”设置模式。
    PS2_Cmd(0X00);
    PS2_Cmd(0X00);
    PS2_Cmd(0X00);
    PS2_Cmd(0X00);
    CS_H;
    BSP_DelayUs(16);
}
/** 振动设置。 */
void PS2_VibrationMode(void)
{
    CS_L;
    BSP_DelayUs(16);
    PS2_Cmd(0x01);
    PS2_Cmd(0x4D);
    PS2_Cmd(0X00);
    PS2_Cmd(0x00);
    PS2_Cmd(0X01);
    CS_H;
    BSP_DelayUs(16);
}
/** 完成并保存配置。 */
void PS2_ExitConfing(void)
{
    CS_L;
    BSP_DelayUs(16);
    PS2_Cmd(0x01);
    PS2_Cmd(0x43);
    PS2_Cmd(0X00);
    PS2_Cmd(0x00);
    PS2_Cmd(0x5A);
    PS2_Cmd(0x5A);
    PS2_Cmd(0x5A);
    PS2_Cmd(0x5A);
    PS2_Cmd(0x5A);
    CS_H;
    BSP_DelayUs(16);
}
/** 手柄配置初始化。 */
void PS2_SetInit(void)
{
    PS2_ShortPoll();
    PS2_ShortPoll();
    PS2_ShortPoll();
    PS2_EnterConfing(); // 进入配置模式
    PS2_TurnOnAnalogMode(); // “红绿灯”配置模式，并选择是否保存
    PS2_ExitConfing(); // 完成并保存配置
}
/** 读取手柄信息。 */
void PS2_Receive(void)
{
    if (PS2_ON_Flag) {
        PS2_LX = PS2_AnologData(PSS_LX);
        PS2_LY = PS2_AnologData(PSS_LY);
        PS2_RX = PS2_AnologData(PSS_RX);
        PS2_RY = PS2_AnologData(PSS_RY);
    }
    PS2_KEY = PS2_DataKey();
}
