#ifndef NEW_LEGGROUP_H
#define NEW_LEGGROUP_H

#include "pca9685.h"

/*
 * 打包层 - 步态组(LegGroup)管理类
 * 
 * 设计思路：
 * - 管理一个步态组的所有舵机(9个：前中后腿各3关节)
 * - 核心功能：将原始目标角度平滑分割为多个微步(step)
 * - 时间控制：基于TIME_INTERVAL的固定频率执行
 * 
 * 数据流转：
 * 1. 接收：target_angle[] + phase_time → 计算step次数
 * 2. 处理：计算每步增量 step_angle[] 和余数 remained_angle[]
 * 3. 发送：逐步累加 origin_angle[]，输出PWM
 * 
 * 状态机(IDLE → RECEIVING → IDLE → PROCESSING → IDLE → MOVING → IDLE)：
 * - IDLE: 空闲，等待新指令
 * - RECEIVING: 接收并存储目标角度，计算分割次数
 * - PROCESSING: 计算每步的角度增量
 * - MOVING: 执行微步运动(多次调用send_data)
 */

#define TIME_INTERVAL 200        // 每个微步的时间间隔(ms)，控制运动平滑度

// LegGroup状态机：管理步态组的工作状态
typedef enum
{
    IDLE = 0,                   // 空闲状态，等待新相位数据
    MOVING = 1,                 // 运动中，正在执行微步序列
    PROCESSING = 2,             // 处理中，计算角度增量
    RECEIVING = 3,              // 接收中，存储目标角度
} leggroup_state;

// 时间间隔检查标志：控制运动节奏
typedef enum
{
    MOVING_FLAG_OK = 0,         // 时间间隔已到，可以执行下一步
    MOVING_FLAG_ERROR = -1      // 时间间隔未到，继续等待
} moving_flag;

// 发送状态：通知上层phase发送进度
typedef enum
{
    SEND_OK = 0,                // 当前子相位所有微步发送完成
    SENDING = 1,                // 正在发送微步中
} leggroup_send_state;

class leggroup
{
    public:
    pca9685& leg_pca9685;                           // 关联的PCA9685驱动对象

    // === 状态变量 ===
    leggroup_state state = IDLE;                     // 当前工作状态
    moving_flag step_flag = MOVING_FLAG_OK;          // 时间间隔标志
    leggroup_send_state current_send_state = SEND_OK; // 发送进度状态

    // === 时间控制 ===
    unsigned long last_time = 0;                     // 上次执行微步的时间戳
    uint16_t step_process_counts = 0;                // 当前子相位已执行微步计数

    // === 角度数据 ===
    uint8_t origin_angle[CH_NUM] = {0};              // 当前实际角度(起始点)
    uint8_t target_angle[CH_NUM] = {0};              // 目标角度(终点)
    
    // === 分割计算数据 ===
    int step_angle[CH_NUM] = {0};                    // 每微步的角度增量
    int remained_angle[CH_NUM] = {0};                // 最后一步的余数补偿
    uint16_t step_counts = 1;                        // 总微步数(根据phase_time计算)

    // === 构造函数与方法 ===
    leggroup(pca9685& pca);                          // 构造函数，绑定PCA9685
    
    void set_origin(uint8_t* angle);                 // 同步origin_angle与物理位置
    
    moving_flag get_step_flag();                     // 检查时间间隔，控制运动节奏
    void angle_phase_receive(uint8_t* angle, uint16_t phase_time);  // 接收目标角度
    void data_processing();                          // 计算微步分割
    leggroup_send_state send_data();                 // 执行单个微步(非阻塞)
};

#endif