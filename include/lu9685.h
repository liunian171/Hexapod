#ifndef __LU9685_H
#define __LU9685_H

#include <Arduino.h>
#include <Wire.h>

#define PWM_R_ADRESS 0x00
#define PWM_L_ADRESS 0x01
#define LU9685_CH_NUM 20



void lu9685_wire_init(void);


class lu9685
{
private:
  uint8_t address;  // IIC地址
  uint8_t angle[LU9685_CH_NUM];    // 角度变量

public:
  // 构造函数
  lu9685(uint8_t iic_address);

  // 设置角度（多通道数组,一次设置一个步态组
  void set_angle(uint8_t angle[LU9685_CH_NUM]);
  
};

#endif