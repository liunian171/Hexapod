#include "pca9685.h"

/*
 * PCA9685驱动层实现
 * 
 * 核心功能：
 * 1. 初始化I2C通信和PWM频率
 * 2. 将抽象的角度值(0-180°)转换为PCA9685的PWM计数值(102-512)
 * 3. 批量设置所有通道，实现同步运动
 * 
 * 角度映射关系：
 * - 输入角度: 0-180° (用户友好)
 * - PWM脉宽: 0.5ms-2.5ms (舵机标准)
 * - 计数映射: 102-512 (PCA9685在50Hz下的计数值)
 */

pca9685::pca9685(uint16_t addr):driv(addr)
{
    // 初始化驱动对象，设置I2C地址
}

void pca9685::begin()
{
    driv.begin();           // 启动I2C通信
    driv.setPWMFreq(50);    // 设置PWM频率50Hz(舵机标准频率)
}

void pca9685::set_all_ch(uint8_t *angle)
{
    // 遍历所有通道，同步设置角度
    for (int i = 0; i < CH_NUM; i++)
    {
        driv.setPWM(i, 0, angle_convert(angle[i]));
        // setPWM(通道号, 起始计数(始终0), 结束计数(脉宽))
    }
}

uint16_t pca9685::angle_convert(uint8_t angle)
{
    // 线性映射：0-180° → SERVO_MIN-SERVO_MAX
    return map(angle, 0, 180, SERVO_MIN, SERVO_MAX);
}