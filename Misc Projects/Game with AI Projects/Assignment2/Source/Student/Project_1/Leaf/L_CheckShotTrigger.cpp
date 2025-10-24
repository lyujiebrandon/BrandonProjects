#include "pch.h"
#include "L_CheckShotTrigger.h"

L_CheckShotTrigger::L_CheckShotTrigger() {}

void L_CheckShotTrigger::on_enter()
{
    BehaviorNode::on_enter();
}

void L_CheckShotTrigger::on_update(float dt)
{
    // Check if shot should be triggered
    bool startShot = false;
    bool ballWithShooter = false;

    try {
        startShot = agent->get_blackboard().get_value<bool>("StartTrajectory");
        ballWithShooter = agent->get_blackboard().get_value<bool>("BallWithShooter");
    }
    catch (...) {
        agent->get_blackboard().set_value("StartTrajectory", false);
        agent->get_blackboard().set_value("BallWithShooter", false);
        startShot = false;
        ballWithShooter = false;
    }

    if (startShot && ballWithShooter)
    {
        on_success(); // Start shot sequence
    }
    else
    {
        on_failure(); // Not ready for shot yet
    }
}