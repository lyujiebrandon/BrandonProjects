#include "pch.h"
#include "L_CheckPassTrigger.h"

L_CheckPassTrigger::L_CheckPassTrigger() {}

void L_CheckPassTrigger::on_enter()
{
    BehaviorNode::on_enter();
}

void L_CheckPassTrigger::on_update(float dt)
{
    // Simple time-based trigger - pass after 2 seconds
    static float passTimer = 0.0f;
    passTimer += dt;

    if (passTimer >= 2.0f)
    {
        passTimer = 0.0f; // Reset for potential future passes
        on_success(); // Trigger pass
    }
    else
    {
        on_failure(); // Keep waiting
    }
}