#ifndef _PCA9685_H_
#define _PCA9685_H_

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>

/*
 * 驱动层 - PCA9685舵机驱动板封装
 * 
 * 设计思路：
 * - 封装Adafruit PWM驱动库，简化舵机控制
 * - 16通道PWM输出，每个通道对应一个舵机
 * - 角度范围0-180°线性映射到PWM脉宽(SERVO_MIN~SERVO_MAX)
 * - 50Hz PWM频率(20ms周期)，标准舵机控制频率
 * 
 * 在六足机器人中：
 * - 一块PCA9685驱动一个步态组(9个舵机：前中后腿各3个关节)
 * - 实际使用16通道中的9个，剩余通道备用
 */

#define CH_NUM 16                          // 总通道数(实际使用9个)
const int SERVO_MIN = 102;                 // 0°对应PWM脉宽(102/4096*20ms≈0.5ms)
const int SERVO_MAX = 512;                 // 180°对应PWM脉宽(512/4096*20ms≈2.5ms)

uint16_t angle_convert(uint8_t angle);     // 角度到PWM值的转换函数

class pca9685
{
    public:
    Adafruit_PWMServoDriver driv;          // 底层驱动对象
    pca9685(uint16_t addr);                // 构造函数，传入I2C地址(默认0x40)
    void begin(void);                      // 初始化：启动驱动，设置50Hz频率
    void set_all_ch(uint8_t *angle);       // 一次性设置所有通道角度
    uint16_t angle_convert(uint8_t angle); // 角度转换(0-180° → PWM计数值)
};

#endif