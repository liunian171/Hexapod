#include "command_layer.h"

command_layer::command_layer(phase &groupA, phase &groupB)
    : phaseGroupA(groupA), phaseGroupB(groupB)
{
}

void command_layer::start()
{
    current_timing = TIMING_1;
    cycle_count = 0;
    cmd_state = CMD_RUNNING;

    phaseGroupA.receving(swingPhaseMap);
    phaseGroupB.receving(supportPhaseMap);
}

void command_layer::stop()
{
    cmd_state = CMD_STOPPED;
}

void command_layer::update()
{
    if (cmd_state != CMD_RUNNING)
        return;

    phaseGroupA.processing();
    phaseGroupA.sending();
    phaseGroupB.processing();
    phaseGroupB.sending();

    // 两组都完成当前大相位，切换到下一时序
    if (phaseGroupA.state == PHASE_STATE_PHASE_FINISH &&
        phaseGroupB.state == PHASE_STATE_PHASE_FINISH)
    {
        if (current_timing == TIMING_1)
        {
            // A: 摆动→支撑, B: 支撑→摆动
            current_timing = TIMING_2;
            phaseGroupA.receving(supportPhaseMap);
            phaseGroupB.receving(swingPhaseMap);
        }
        else
        {
            // A: 支撑→摆动, B: 摆动→支撑
            current_timing = TIMING_1;
            phaseGroupA.receving(swingPhaseMap);
            phaseGroupB.receving(supportPhaseMap);
            cycle_count++;
        }
    }
}

timing_sequence command_layer::get_current_timing()
{
    return current_timing;
}

command_state command_layer::get_state()
{
    return cmd_state;
}
