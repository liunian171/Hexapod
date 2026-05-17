#ifndef PHASEMAP_H
#define PHASEMAP_H

#include "pca9685.h"

/*
 * 相位映射表 - 定义所有步态相位的原始数据
 * 
 * 通道布局(16通道，实际使用9个)：
 *   通道0-2: 电机A(髋)
 *   通道3-5: 电机B(膝)
 *   通道6-8: 电机C(踝)
 *   通道9-15: 预留(90值)
 * 
 * 方向说明：
 *   从机器人右侧看，足端轨迹顺时针行走：
 *   下前→上前→上后→下后→下前  (Lift→Back→Land→Push)
 *   
 *   髋A: 80=后, 100=前
 *   膝B: 90=下(直), 100=上(弯)
 */

// ==================== 硬件地址定义 ====================
#define PCA_ADDR_GROUP_A  0x40
#define PCA_ADDR_GROUP_B  0x41

// ==================== 摆动相定义(足在空中) ====================
#define SWING_PHASE_COUNT 4

// LiftAtFront：在前方抬膝(B弯，髋保持在前)
#define LIFT_FRONT_ANGLE {100, 100, 100,  90, 90, 90,  180, 180, 180, 90, 90, 90, 90, 90, 90, 90}
#define LIFT_FRONT_DURATION 600

// HoldAfterLiftFront：保持
#define HOLD_LIFT_FRONT_ANGLE {100, 100, 100,  100, 100, 100,  180, 180, 180, 90, 90, 90, 90, 90, 90, 90}
#define HOLD_LIFT_FRONT_DURATION 400

// BackSwing：足在空中后摆(髋后收，膝保持弯)
#define BACK_SWING_ANGLE {80, 80, 80,  100, 100, 100,  180, 180, 180, 90, 90, 90, 90, 90, 90, 90}
#define BACK_SWING_DURATION 600

// HoldAfterBackSwing：保持
#define HOLD_BACK_SWING_ANGLE {80, 80, 80,  100, 100, 100,  180, 180, 180, 90, 90, 90, 90, 90, 90, 90}
#define HOLD_BACK_SWING_DURATION 400

// ==================== 支撑相定义(足着地) ====================
#define SUPPORTING_PHASE_COUNT 4

// LandAtBack：在后方放膝(膝伸直，髋保持在后)
#define LAND_BACK_ANGLE {80, 80, 80,  90, 90, 90,  180, 180, 180, 90, 90, 90, 90, 90, 90, 90}
#define LAND_BACK_DURATION 600

// HoldAfterLandBack：保持
#define HOLD_LAND_BACK_ANGLE {80, 80, 80,  90, 90, 90,  180, 180, 180, 90, 90, 90, 90, 90, 90, 90}
#define HOLD_LAND_BACK_DURATION 400

// ForwardPush：足着地前推(髋前伸，膝保持直)
#define FORWARD_PUSH_ANGLE {100, 100, 100,  90, 90, 90,  180, 180, 180, 90, 90, 90, 90, 90, 90, 90}
#define FORWARD_PUSH_DURATION 600

// HoldAfterForwardPush：保持
#define HOLD_FORWARD_PUSH_ANGLE {100, 100, 100,  90, 90, 90,  180, 180, 180, 90, 90, 90, 90, 90, 90, 90}
#define HOLD_FORWARD_PUSH_DURATION 400

#endif
