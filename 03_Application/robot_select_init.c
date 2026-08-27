#include "robot_select_init.h"

Robot_Parament_InitTypeDef Robot_Parament;

/** 根据电位器档位选择车型，并初始化对应的机械参数。 */
void Robot_Select(void)
{
    Divisor_Mode = 2048 / CAR_NUMBER + 5;
    Car_Mode = (int)(Get_adc_Average(Potentiometer, 10) / Divisor_Mode);
    if (Car_Mode > Tank_Car) {
        Car_Mode = Tank_Car;
    }

    switch (Car_Mode) {
        case Mec_Car:
            Robot_Init(MEC_wheelspacing, MEC_axlespacing, 0, HALL_30F,
                       Photoelectric_500, Mecanum_75);
            break;
        case Omni_Car:
            Robot_Init(0, 0, Omni_Turn_Radiaus_109, HALL_30F,
                       Photoelectric_500, FullDirecion_60);
            break;
        case Akm_Car:
            Robot_Init(Akm_wheelspacing, Akm_axlespacing, 0, HALL_30F,
                       Photoelectric_500, Black_WheelDiameter);
            break;
        case Diff_Car:
            Robot_Init(Diff_wheelSpacing, 0, 0, HALL_30F,
                       Photoelectric_500, Black_WheelDiameter);
            break;
        case FourWheel_Car:
            Robot_Init(Four_Mortor_wheelSpacing, Four_Mortor__axlespacing, 0,
                       HALL_30F, Photoelectric_500, Black_WheelDiameter);
            break;
        case Tank_Car:
        default:
            Robot_Init(Tank_wheelSpacing, 0, 0, HALL_30F,
                       Photoelectric_500, Tank_WheelDiameter);
            break;
    }
}

/**
 * 根据机械尺寸、电机减速比和编码器精度计算运动学参数。
 *
 * 麦克纳姆轮车型传入的轮距和轴距均为实际尺寸的一半。
 */
void Robot_Init(double wheelspacing, float axlespacing, float omni_turn_radiaus,
                float gearratio, float accuracy, float tyre_diameter)
{
    Robot_Parament.WheelSpacing = wheelspacing;
    Robot_Parament.AxleSpacing = axlespacing;
    Robot_Parament.OmniTurnRadiaus = omni_turn_radiaus;
    Robot_Parament.GearRatio = gearratio;
    Robot_Parament.EncoderAccuracy = accuracy;
    Robot_Parament.WheelDiameter = tyre_diameter;

    Encoder_precision = EncoderMultiples * Robot_Parament.EncoderAccuracy *
                        Robot_Parament.GearRatio;
    Wheel_perimeter = Robot_Parament.WheelDiameter * PI;
    Wheel_spacing = Robot_Parament.WheelSpacing;
    Axle_spacing = Robot_Parament.AxleSpacing;
    Omni_turn_radiaus = Robot_Parament.OmniTurnRadiaus;
}
