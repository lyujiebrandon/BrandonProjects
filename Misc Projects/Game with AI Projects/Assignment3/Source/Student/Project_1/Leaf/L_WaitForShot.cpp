#include "pch.h"
#include "L_WaitForShot.h"

L_WaitForShot::L_WaitForShot() : waitTimer(0.0f), maxWaitTime(5.0f) {}

void L_WaitForShot::on_enter()
{
    BehaviorNode::on_enter();
    waitTimer = 0.0f;

    // Ball stays with shooter, ready for shot
    agent->set_color(Vec3(1.0f, 0.5f, 0.0f)); // Back to orange
}

void L_WaitForShot::on_update(float dt)
{
    waitTimer += dt;

    // Check if shot should start
    bool shotTriggered = false;
    try {
        shotTriggered = agent->get_blackboard().get_value<bool>("StartTrajectory");
    }
    catch (...) {
        agent->get_blackboard().set_value("StartTrajectory", false);
    }

    if (shotTriggered)
    {
        // Shot triggered, move to shooting sequence
        on_success();
    }
    else if (waitTimer >= maxWaitTime)
    {
        // Timeout - force shot or reset
        agent->get_blackboard().set_value("StartTrajectory", true);
        on_success();
    }
}