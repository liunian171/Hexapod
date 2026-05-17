#ifndef COMMAND_LAYER_H
#define COMMAND_LAYER_H

#include "phase.h"
#include "phasemap.h"

/*
 * 结构层 - 时序命令层(CommandLayer)
 * 
 * 管理两个步态组的时序协调，实现交替三角步态(tripod gait)。
 * 两组步态始终执行相反相位，保证至少3条腿着地。
 * 
 * 时序循环：
 *   时序1: A组→摆动相, B组→支撑相
 *   时序2: A组→支撑相, B组→摆动相
 *   循环回到时序1
 */

typedef enum
{
    TIMING_1,           // A组→摆动相, B组→支撑相
    TIMING_2            // A组→支撑相, B组→摆动相
} timing_sequence;

typedef enum
{
    CMD_IDLE,
    CMD_RUNNING,
    CMD_STOPPED
} command_state;

class command_layer
{
public:
    phase &phaseGroupA;
    phase &phaseGroupB;

    command_state cmd_state = CMD_IDLE;
    timing_sequence current_timing = TIMING_1;
    uint32_t cycle_count = 0;

    command_layer(phase &groupA, phase &groupB);

    void update(void);
    void start(void);
    void stop(void);

    timing_sequence get_current_timing(void);
    command_state get_state(void);
};

#endif
