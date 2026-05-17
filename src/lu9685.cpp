#include "lu9685.h"

    /*
    先写Motor类（驱动单个舵机）
    用3个Motor对象组成Leg类（控制一条腿）
    用6个Leg对象组成Robot类（控制整个机器人）
    */

/*
uint16_t angle2pulse_convert(uint8_t angle)
{
    uint16_t pulse_us =SERVO_MIN_PULSE_US;
    pulse_us =map(angle,SERVO_MIN_ANGLE,SERVO_MAX_ANGLE,SERVO_MIN_PULSE_US,SERVO_MAX_PULSE_US);
    return pulse_us;
}
*/

void lu9685_wire_init(void)
{
Wire.begin();
}


lu9685::lu9685(uint8_t iic_address)
{
  address = iic_address;
}

// 设置舵机角度（多通道）
void lu9685::set_angle(uint8_t angle[LU9685_CH_NUM])
{
  Wire.beginTransmission(address);   // 启动IIC传输
  Wire.write(0XFD);                    // 发送命令
  Wire.write(angle, LU9685_CH_NUM);  // 发送角度数组
  Wire.endTransmission();            // 结束传输
  delay(1);
}

