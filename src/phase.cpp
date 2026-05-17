#include "phase.h"
#include "phasemap.h"

/*
 * Phase控制层实现
 * 
 * 状态机流转：
 * IDLE → RECEIVE_READY → RECEIVING → PROCESS_READY → PROCESSING 
 * → SEND_READY → SENDING → SON_PHASE_FINISH → PROCESS_READY(循环) 
 * → PHASE_FINISH → IDLE
 * 
 * 调用时序(在loop中)：
 *   receving()    - 只在IDLE/PHASE_FINISH时生效
 *   processing()  - 在SON_PHASE_FINISH时处理下一个子相位
 *   sending()     - 驱动LeGroup逐步发送(非阻塞)
 */

// === 定义子相位实例(使用phasemap.h中的宏) ===
const sonphase
    // 摆动相：足在空中的动作
    LiftFront = {LIFT_FRONT_ANGLE, LIFT_FRONT_DURATION},
    HoldLiftFront = {HOLD_LIFT_FRONT_ANGLE, HOLD_LIFT_FRONT_DURATION},
    BackSwing = {BACK_SWING_ANGLE, BACK_SWING_DURATION},
    HoldBackSwing = {HOLD_BACK_SWING_ANGLE, HOLD_BACK_SWING_DURATION},
    // 支撑相：足着地的动作
    LandBack = {LAND_BACK_ANGLE, LAND_BACK_DURATION},
    HoldLandBack = {HOLD_LAND_BACK_ANGLE, HOLD_LAND_BACK_DURATION},
    ForwardPush = {FORWARD_PUSH_ANGLE, FORWARD_PUSH_DURATION},
    HoldForwardPush = {HOLD_FORWARD_PUSH_ANGLE, HOLD_FORWARD_PUSH_DURATION};

// === 构建大相位数组 ===
sonphase swingPhaseArray[SWING_PHASE_COUNT] = {LiftFront, HoldLiftFront, BackSwing, HoldBackSwing};
sonphase supportPhaseArray[SUPPORTING_PHASE_COUNT] = {LandBack, HoldLandBack, ForwardPush, HoldForwardPush};

// === 构建相位映射表 ===
phase_map
    swingPhaseMap = {SWING_PHASE, swingPhaseArray, SWING_PHASE_COUNT},
    supportPhaseMap = {SUPPORTING_PHASE, supportPhaseArray, SUPPORTING_PHASE_COUNT};

phase::phase(leggroup &leggroup) : leggroup_t(leggroup)
{
    // 绑定LeGroup对象引用
}

void phase::receving(phase_map &phase_map)
/*
 * 阶段1：接收大相位数据
 * 
 * 功能：
 * - 仅在IDLE或PHASE_FINISH时接收新相位(保护正在执行的相位)
 * - 需要确认LeGroup空闲(SEND_OK)才能接收
 * - 复制相位映射表数据，重置子相位索引
 * 
 * 状态转换：IDLE/PHASE_FINISH → RECEIVE_READY → RECEIVING → PROCESS_READY
 */
{
    // 前置条件检查：空闲状态 且 LeGroup发送完成
    if (state == PHASE_STATE_IDLE || state == PHASE_STATE_PHASE_FINISH)
        if (leggroup_t.current_send_state == SEND_OK)
            state = PHASE_STATE_RECEIVE_READY;
        else
            return;  // LeGroup忙，等待

    switch (state)
    {
    case PHASE_STATE_RECEIVE_READY:
        current_sonphaseIndex = 0;                           // 重置子相位索引
        state = PHASE_STATE_RECEIVING;
        type = phase_map.map_phase_type;                     // 复制相位类型
        sonPhase = phase_map.map_sonPhase;                   // 复制子相位数组指针
        sonPhaseCount = phase_map.map_sonPhaseCount;         // 复制子相位数量
        state = PHASE_STATE_PROCESS_READY;                   // 准备处理
        break;
    default:
        return;
    }
}

void phase::processing()
/*
 * 阶段2：处理当前子相位
 * 
 * 功能：
 * - 从子相位数组中取出当前索引的子相位数据
 * - 传递给LeGroup进行接收和分割计算
 * - 仅在LeGroup空闲时处理
 * 
 * 状态转换：
 * - 初始：PROCESS_READY → PROCESSING → SEND_READY
 * - 循环：SON_PHASE_FINISH → PROCESS_READY → PROCESSING → SEND_READY
 */
{
    // LeGroup忙，等待
    if (leggroup_t.current_send_state != SEND_OK)
        return;
    
    // 前一个子相位完成，准备下一个
    if (state == PHASE_STATE_SON_PHASE_FINISH && leggroup_t.current_send_state == SEND_OK)
        state = PHASE_STATE_PROCESS_READY;
    
    switch (state)
    {
    case PHASE_STATE_PROCESS_READY:
        state = PHASE_STATE_PROCESSING;
        
        // 取出当前子相位的角度和时间
        current_angle = sonPhase[current_sonphaseIndex].angle;
        current_duration = sonPhase[current_sonphaseIndex].duration;
        
        // 传递给LeGroup：接收目标 → 计算分割
        leggroup_t.angle_phase_receive(current_angle, current_duration);
        leggroup_t.data_processing();
        
        state = PHASE_STATE_SEND_READY;  // 准备发送
        break;
    default:
        return;
    }
}

void phase::sending()
/*
 * 阶段3：驱动执行(多次调用，非阻塞)
 * 
 * 功能：
 * - 首次调用时从SEND_READY转为SENDING
 * - 每次调用驱动LeGroup执行一个微步
 * - 子相位完成时：索引++，判断是否全部完成
 * 
 * 状态转换：
 * - 发送中：SEND_READY → SENDING → SENDING(循环) → SON_PHASE_FINISH
 * - 全部完成：SON_PHASE_FINISH → PHASE_FINISH
 * - 还有下一个：SON_PHASE_FINISH → PROCESS_READY(由processing处理)
 */
{
    // 首次发送：切换状态
    if (state == PHASE_STATE_SEND_READY)
        state = PHASE_STATE_SENDING;
    
    switch (state)
    {
    case PHASE_STATE_SENDING:
        // 驱动LeGroup执行一个微步
        leggroup_t.send_data();
        
        // 检查当前子相位是否完成
        if (leggroup_t.current_send_state == SEND_OK && leggroup_t.step_process_counts == 0)
        {
            current_sonphaseIndex++;  // 指向下一个子相位
            
            if (current_sonphaseIndex >= sonPhaseCount)
            {
                // 所有子相位完成：清理数据，标记大相位完成
                current_angle = nullptr;
                current_duration = 0;
                current_sonphaseIndex = 0;
                state = PHASE_STATE_PHASE_FINISH;
            }
            else
            {
                // 还有子相位：标记当前完成
                state = PHASE_STATE_SON_PHASE_FINISH;
            }
        }
        break;
    default:
        return;
    }
}
