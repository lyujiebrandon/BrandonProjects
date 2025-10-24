#include "pch.h"
#include "L_ReceivePass.h"

L_ReceivePass::L_ReceivePass()
    : waitingForPass(false)
    , waitTimer(0.0f)
    , maxWaitTime(5.0f)
{}

void L_ReceivePass::on_enter()
{
    BehaviorNode::on_enter();
    waitingForPass = true;
    waitTimer = 0.0f;

    // Store shooter position for passer to target
    Vec3 shooterPos = agent->get_position();
    agent->get_blackboard().set_value("ShooterPosX", shooterPos.x);
    agent->get_blackboard().set_value("ShooterPosY", shooterPos.y);
    agent->get_blackboard().set_value("ShooterPosZ", shooterPos.z);

    // Signal ready to receive pass
    agent->get_blackboard().set_value("ReadyForPass", true);
    agent->get_blackboard().set_value("PassComplete", false);

    // Visual feedback
    agent->set_color(Vec3(1.0f, 1.0f, 0.0f)); // Yellow when waiting for pass
}

void L_ReceivePass::on_update(float dt)
{
    waitTimer += dt;

    // Check if pass is complete
    bool passComplete = false;
    try {
        passComplete = agent->get_blackboard().get_value<bool>("PassComplete");
    }
    catch (...) {
        agent->get_blackboard().set_value("PassComplete", false);
    }

    if (passComplete)
    {
        // Pass received successfully
        agent->set_color(Vec3(0.0f, 1.0f, 0.0f)); // Green when ball received
        agent->get_blackboard().set_value("ReadyForPass", false);
        on_success();
    }
    else if (waitTimer >= maxWaitTime)
    {
        // Timeout waiting for pass
        agent->set_color(Vec3(1.0f, 0.0f, 0.0f)); // Red if no pass received
        on_failure();
    }
    else
    {
        // Continue waiting, animate expectation
        float intensity = 0.5f + 0.5f * sin(waitTimer * 4.0f); // Pulsing effect
        agent->set_color(Vec3(1.0f, 1.0f, intensity));

    }
}