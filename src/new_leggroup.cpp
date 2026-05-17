#include "new_leggroup.h"
#include <string.h>

/*
 * LegGroup打包层实现
 * 
 * 核心算法：角度平滑分割
 * 
 * 例：从0°到30°，持续800ms，TIME_INTERVAL=400ms
 *   step_counts = 800/400 = 2
 *   step_angle = (30-0)/(2-1) = 30 (前n-1步增量)
 *   remained_angle = (30-0) - 30*(2-1) = 0 (最后一步补偿)
 * 
 * 步骤1: origin += 30 → 30° → 输出
 * 步骤2: origin += 0  → 30° → 输出(保持) → 完成
 * 
 * 非整除情况：
 * 例：从0°到100°，持续1000ms
 *   step_counts = ceil(1000/400) = 3
 *   step_angle = (100-0)/(3-1) = 50
 *   remained_angle = 100 - 50*2 = 0
 * 
 * 步骤1: 0+50=50°
 * 步骤2: 50+50=100°
 * 步骤3: 100+0=100° → 完成
 */

leggroup::leggroup(pca9685 &pca) : leg_pca9685(pca)
{
    // 绑定PCA9685驱动对象
}

void leggroup::set_origin(uint8_t* angle)
/*
 * 同步origin_angle与物理位置
 * 必须在setup()中调用，确保计算起点与实际舵机位置一致
 */
{
    for (int i = 0; i < CH_NUM; i++)
        origin_angle[i] = angle[i];
}

moving_flag leggroup::get_step_flag()
/*
 * 时间间隔检查
 * 功能：确保微步按固定频率执行，避免运动过快或过慢
 * 返回：OK表示可以执行下一步，ERROR表示需要等待
 */
{
    if (millis() - last_time >= TIME_INTERVAL)
    {
        last_time = millis();  // 更新时间戳
        if (state == IDLE || state == MOVING)
            return MOVING_FLAG_OK;     // 可以执行下一步
        else
            return MOVING_FLAG_ERROR;   // 状态不匹配(逻辑保护)
    }
    else
        return MOVING_FLAG_ERROR;       // 时间未到，继续等待
}

void leggroup::angle_phase_receive(uint8_t *angle, uint16_t phase_time)
/*
 * 接收子相位数据
 * 功能：
 * 1. 存储目标角度数组
 * 2. 根据持续时间和时间间隔计算微步总数
 * 3. 公式：step_counts = ceil(phase_time / TIME_INTERVAL)
 */
{
    switch (state)
    {
    case IDLE:  // 仅在空闲时接收
    {
        state = RECEIVING;
        
        // 计算分割次数：向上取整
        if (phase_time == 0)
            step_counts = 1;    // 避免除零，至少执行1步
        else
            step_counts = (phase_time + TIME_INTERVAL - 1) / TIME_INTERVAL;
        
        // 存储目标角度
        for (int i = 0; i < CH_NUM; i++)
            target_angle[i] = angle[i];
        
        state = IDLE;  // 接收完成，回到空闲
        break;
    }
    default:
        break;
    }
}

void leggroup::data_processing()
/*
 * 角度分割计算
 * 算法：
 * - 前(step_counts-1)步：每步移动 step_angle
 * - 最后一步：补偿余数 remained_angle (处理非整除情况)
 * - 特殊情况(step_counts=1)：直接输出目标角度
 */
{
    switch (state)
    {
    case IDLE:
        state = PROCESSING;
        
        if (step_counts > 1)
        {
            // 正常分割：前n-1步均分，最后一步补偿余数
            for (int i = 0; i < CH_NUM; i++)
            {
                step_angle[i] = (target_angle[i] - origin_angle[i]) / (step_counts - 1);
                remained_angle[i] = (target_angle[i] - origin_angle[i]) - step_angle[i] * (step_counts - 1);
            }
        }
        else
        {
            // 单步执行：直接到目标角度
            for (int i = 0; i < CH_NUM; i++)
            {
                step_angle[i] = 0;
                remained_angle[i] = (target_angle[i] - origin_angle[i]);
            }
        }
        
        state = IDLE;
        break;
    default:
        break;
    }
}

leggroup_send_state leggroup::send_data()
/*
 * 微步执行(非阻塞)
 * 每次调用执行一个微步，逐步逼近目标角度
 * 
 * 流程：
 * 1. 检查时间间隔(控制运动节奏)
 * 2. 前n-1步：累加 step_angle
 * 3. 最后一步：累加 remained_angle
 * 4. 输出PWM信号
 * 5. 所有微步完成后重置计数器
 * 
 * 返回：SEND_OK(子相位完成) 或 SENDING(继续执行)
 */
{
    step_flag = get_step_flag();
    
    switch (step_flag)
    {
    case MOVING_FLAG_OK:
        state = MOVING;
        {
            // 判断是否为最后一步
            if (step_process_counts < step_counts - 1)
            {
                // 常规步骤：累加固定增量
                for (int i = 0; i < CH_NUM; i++)
                    origin_angle[i] += step_angle[i];
            }
            else
            {
                // 最后一步：累加余数(精确到达目标)
                for (int i = 0; i < CH_NUM; i++)
                    origin_angle[i] += remained_angle[i];
            }
            
            // 通过PCA9685输出PWM信号
            leg_pca9685.set_all_ch(origin_angle);
            step_process_counts++;
            
            // 检查是否完成所有微步
            if (step_process_counts >= step_counts)
            {
                // 子相位完成：重置计数器
                step_process_counts = 0;
                memset(step_angle, 0, sizeof(step_angle));
                memset(remained_angle, 0, sizeof(remained_angle));
                state = IDLE;
                current_send_state = SEND_OK;
                return SEND_OK;
            }
            
            current_send_state = SENDING;
            return SENDING;
        }
        
    case MOVING_FLAG_ERROR:
        current_send_state = SENDING;
        return SENDING;  // 等待时间间隔
    }
}

//<<<<<<<<<<问题:同一条腿的每个电机角度不同，但接收的相位时长相同，分割发送次数相同，1)考虑同一相位内每个电机的进行转动的时间区间分布 2)或者保持当前每个电机角度等次数分割  都涉及到角度逆解
//<<<<<<<<<<问题:一个相位周期内腿的运动轨迹不是标准的矩形,腿离地不是竖直向上抬,而是往前上台,考虑同时输出多个关节电机此次分割输出的角度
//<<<<<<<<<从机身侧面看，一条腿的足端在一个周期内的运动轨迹，其理想化的简化模型是一个倾斜的“三角形”或“平行四边形”
//<<<<<<<<<考虑各种解决方式都能适用的pwm输出方案,相关程序涉及的参数有:  ?   1)分割次数 2)每个分割内每个电机转动的时间区间 3)每个分割内每个电机转动的时间长度 4)每个分割内每个电机转动的时间长度分布 5)每个分割内每个电机转动的时间长度分布的权重 6)每个分割内每个电机转动的时间长度分布的权重分布 7)每个分割内每个电机转动的时间长度分布的权重分布的权重 8)每个分割内每个电机转动的时间长度分布的权重分布的权重分布     ?

//>>>>>>>>>>>>先实现矩形运动轨迹
