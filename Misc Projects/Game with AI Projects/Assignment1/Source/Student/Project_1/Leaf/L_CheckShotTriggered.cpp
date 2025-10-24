#include "pch.h"
#include "L_CheckShotTriggered.h"

L_CheckShotTriggered::L_CheckShotTriggered() : hasCheckedTrigger(false) {}

void L_CheckShotTriggered::on_enter()
{
    BehaviorNode::on_enter();
    hasCheckedTrigger = false;
}

void L_CheckShotTriggered::on_update(float dt)
{
    // Check if a shot has been triggered by shooter
    bool shotTriggered = false;

    try {
        shotTriggered = agent->get_blackboard().get_value<bool>("StartTrajectory");
    }
    catch (...) {
        // Value doesn't exist, shot not triggered yet
        on_failure();
        return;
    }

    if (shotTriggered)
    {
        on_success();
    }
    else
    {
        on_failure();
    }
}