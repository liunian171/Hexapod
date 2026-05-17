#ifndef PHASE_H
#define PHASE_H

#include "new_leggroup.h"
#include <stdint.h>

/*
 * 控制层 - 相位(Phase)管理类
 * 
 * 设计思路：
 * - 管理一个步态组的步态相位(s swing/support phase)
 * - 每个大相位包含多个子相位(如摆动相包含Lift和Translate)
 * - 通过状态机协调子相位的接收→处理→发送流程
 * 
 * 相位概念：
 * - 大相位(phase_map)：完整的步态阶段，如摆动相，支撑相
 * - 子相位(sonphase)：大相位的分解动作，如抬起、前移、着地、后蹬
 * - 微步(step)：子相位的时间分割，每400ms执行一步
 * 
 * 层次结构：
 * 步态周期
 *   ├── 摆动相(大相位)
 *   │   ├── Lift子相位(800ms) → 2个微步
 *   │   └── Translate子相位(800ms) → 2个微步
 *   └── 支撑相(大相位)
 *       ├── Land子相位(800ms) → 2个微步
 *       └── Drive子相位(800ms) → 2个微步
 */

// === 相位类型定义 ===
typedef enum
{
    SWING_PHASE,        // 摆动相：腿在空中摆动
    SUPPORTING_PHASE,   // 支撑相：腿着地支撑
    MIDDLE_PHASE        // 中间状态(初始/过渡)
} phase_type;

// === Phase状态机：管理大相位的生命周期 ===
typedef enum
{
    PHASE_STATE_IDLE,               // 空闲，等待接收大相位数据
    PHASE_STATE_RECEIVE_READY,      // 准备接收(确认LeGroup空闲)
    PHASE_STATE_RECEIVING,          // 接收中(复制相位映射表)
    PHASE_STATE_PROCESS_READY,      // 准备处理(前一个子相位完成)
    PHASE_STATE_PROCESSING,         // 处理中(传给LeGroup计算分割)
    PHASE_STATE_SEND_READY,         // 准备发送(处理完成)
    PHASE_STATE_SENDING,            // 发送中(驱动LeGroup逐步执行)
    PHASE_STATE_SON_PHASE_FINISH,   // 子相位完成(一个子相位执行完毕)
    PHASE_STATE_PHASE_FINISH,       // 大相位完成(所有子相位执行完毕)
    PHASE_STATE_EEROR               // 错误状态
} phase_state;

// === 事件类型(预留，用于事件驱动扩展) ===
typedef enum
{
    EVENT_RECEIVE,      // 接收事件
    EVENT_PROCESS,      // 处理事件
    EVENT_SEND,         // 发送事件
    EVENT_FINISH        // 完成事件
} EVENT;

// === 子相位数据结构 ===
typedef struct sonphase
{
    uint8_t angle[CH_NUM];      // 该子相位的目标角度数组(16通道)
    uint16_t duration;           // 持续时间(ms)，控制运动速度
} sonphase;

// === 大相位映射表 ===
typedef struct phase_map
{
    phase_type map_phase_type;       // 相位类型(摆动/支撑)
    sonphase *map_sonPhase;          // 指向子相位数组的指针
    uint8_t map_sonPhaseCount;       // 子相位数量(如摆动相有2个子相位)
} phase_map;

// 全局相位映射表声明(定义在phase.cpp)
extern phase_map swingPhaseMap;      // 摆动相映射表
extern phase_map supportPhaseMap;    // 支撑相映射表

class phase
{
public:
    leggroup &leggroup_t;                    // 关联的LeGroup对象引用
    
    // === 子相位索引 ===
    uint8_t current_sonphaseIndex = 0;       // 当前执行的子相位索引(0~sonPhaseCount-1)
    
    // === 状态与类型 ===
    phase_state state = PHASE_STATE_IDLE;    // 当前状态机状态
    phase_type type = MIDDLE_PHASE;          // 当前大相位类型
    
    // === 相位数据 ===
    sonphase *sonPhase = nullptr;            // 指向当前大相位的子相位数组
    uint8_t sonPhaseCount = 0;               // 当前大相位的子相位数量
    
    // === 当前子相位数据(处理用) ===
    uint8_t *current_angle = nullptr;        // 当前子相位的角度数组指针
    uint16_t current_duration = 0;           // 当前子相位的持续时间

    phase(leggroup &leggroup);               // 构造函数，绑定LeGroup
    
    // === 三阶段操作(在loop中顺序调用) ===
    void receving(phase_map &phase_map);     // 阶段1：接收大相位数据
    void processing(void);                   // 阶段2：处理当前子相位
    void sending(void);                      // 阶段3：驱动执行(多次调用)
    
    phase_state get_state(void);             // 获取当前状态
};

#endif