#include "system.h"

/* 运行状态与控制参数。保留变量名以兼容原业务协议。 */
u8 Flag_Stop = 0;
int Divisor_Mode;
u8 Car_Mode = Mec_Car;
int Servo;
float RC_Velocity = 350;

/* 履带车巡线参数。 */
float Tank_Car_CCD_KP = 35, Tank_Car_CCD_KI = 140;
float Tank_Car_ELE_KP = 25, Tank_Car_ELE_KI = 200;

/* 全向轮车巡线参数。 */
float Omni_Car_CCD_KP = 10, Omni_Car_CCD_KI = 110;
float Omni_Car_ELE_KP = 9, Omni_Car_ELE_KI = 100;

/* 其他车型的通用巡线参数。 */
float CCD_KP = 50, CCD_KI = 140;
float ELE_KP = 30, ELE_KI = 200;

/* PS2 摇杆原始值及三轴运动目标，移动速度单位为 m/s。 */
float PS2_LX = 128, PS2_LY = 128, PS2_RX = 128, PS2_RY = 128, PS2_KEY;
float Move_X, Move_Y, Move_Z;

/* 电机速度环参数。 */
float Velocity_KP = 700, Velocity_KI = 700;
Smooth_Control smooth_control;
Motor_parameter MOTOR_A, MOTOR_B, MOTOR_C, MOTOR_D;

/* 当前车型的运动学参数。 */
float Encoder_precision;
float Wheel_perimeter;
float Wheel_spacing;
float Axle_spacing;
float Omni_turn_radiaus;

/* 控制源及辅助功能状态。 */
u8 CCD_ON_Flag = 0, APP_ON_Flag = 0, ELE_ON_Flag = 0, Avoid_ON_Flag = 0, Follow_ON_Flag = 0, Along_wall = 0, PS2_ON_Flag = 0;
u8 Flag_Left, Flag_Right, Flag_Direction = 0, Turn_Flag;
u8 PID_Send;

SYS_VAL_t SysVal = {
    .HardWare_Ver = HW_NONE,
    .SoftWare_Ver = V1_00,
    .Time_count = 0,
    .HardWare_charger = 0,
    .SecurityLevel = 1,
    .LED_delay = 1,
};

int POT_val;

int Full_rotation = 16799;

/** 初始化业务所需外设，并根据 IMU 型号选择硬件版本。 */
void systemInit(void)
{
    I2C_GPIOInit();
    uart1_init(115200);
    uart2_init(9600);
    uart5_init(460800);

    if (MPU6050_DEFAULT_ADDRESS == MPU6050_getDeviceID()) {
        SysVal.HardWare_Ver = V1_0;
        PS2_Init();
        PS2_SetInit();
        V1_0_LED_Init();
    } else if (REG_VAL_WIA == ICM20948_getDeviceID()) {
        SysVal.HardWare_Ver = V1_1;
        MX_USB_HOST_Init();
        V1_1_LED_Init();
    } else {
        /* 未识别到受支持的 IMU，禁止带故障状态继续启动。 */
        NVIC_SystemReset();
    }

    Buzzer_Init();
    Enable_Pin();
    OLED_Init();
    KEY_Init();
    Adc_Init();
    Adc_POWER_Init();
    Robot_Select();

    /* TIM8 输出 100 Hz 舵机 PWM；电机 PWM 为 10 kHz。 */
    TIM8_SERVO_Init(9999, 168 - 1);

    TIM1_PWM_Init(16799, 0);
    TIM9_PWM_Init(16799, 0);
    TIM10_PWM_Init(16799, 0);
    TIM11_PWM_Init(16799, 0);

    /* 编码器 A/B/C/D 分别对应电机 C/D/B/A。 */
    Encoder_Init_TIM2();
    Encoder_Init_TIM3();
    Encoder_Init_TIM4();
    Encoder_Init_TIM5();
}
