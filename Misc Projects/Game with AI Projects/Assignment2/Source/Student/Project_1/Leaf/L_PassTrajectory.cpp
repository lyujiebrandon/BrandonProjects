#include "pch.h"
#include "L_PassTrajectory.h"

L_PassTrajectory::L_PassTrajectory()
    : passStarted(false)
    , passTimer(0.0f)
    , passDuration(1.5f)
{}

void L_PassTrajectory::on_enter()
{
    BehaviorNode::on_enter();
    passStarted = false;
    passTimer = 0.0f;

    // Get teammate position as start
    try {
        startPos.x = agent->get_blackboard().get_value<float>("TeammatePassPosX");
        startPos.y = agent->get_blackboard().get_value<float>("TeammatePassPosY");
        startPos.z = agent->get_blackboard().get_value<float>("TeammatePassPosZ");
    }
    catch (...) {
        startPos = Vec3(15.0f, 1.5f, 15.0f); // Default teammate position
        agent->get_blackboard().set_value("TeammatePassPosX", startPos.x);
        agent->get_blackboard().set_value("TeammatePassPosY", startPos.y);
        agent->get_blackboard().set_value("TeammatePassPosZ", startPos.z);
    }

    // Get shooter position as target
    try {   
        targetPos.x = agent->get_blackboard().get_value<float>("ShooterPosX");
        targetPos.y = agent->get_blackboard().get_value<float>("ShooterPosY") + 1.5f; // Chest height
        targetPos.z = agent->get_blackboard().get_value<float>("ShooterPosZ");
    }
    catch (...) {
        targetPos = Vec3(35.0f, 1.5f, 35.0f); // Default shooter position
        agent->get_blackboard().set_value("ShooterPosX", 35.0f);
        agent->get_blackboard().set_value("ShooterPosY", 0.0f);
        agent->get_blackboard().set_value("ShooterPosZ", 35.0f);
    }
}

void L_PassTrajectory::on_update(float dt)
{
    if (!passStarted)
    {
        // Start pass
        agent->set_position(startPos);
        agent->set_color(Vec3(1.0f, 0.0f, 1.0f)); // Magenta during pass
        agent->get_blackboard().set_value("PassInProgress", true);
        passStarted = true;
    }

    passTimer += dt;

    // Update ball position during pass
    if (passTimer < passDuration)
    {
        float progress = passTimer / passDuration;

        // Calculate current position with arc
        Vec3 currentPos;
        currentPos.x = startPos.x + (targetPos.x - startPos.x) * progress;
        currentPos.z = startPos.z + (targetPos.z - startPos.z) * progress;

        // Small arc for pass
        float baseHeight = startPos.y + (targetPos.y - startPos.y) * progress;
        float arcHeight = 2.0f;
        float arcOffset = arcHeight * 4.0f * progress * (1.0f - progress);
        currentPos.y = baseHeight + arcOffset;

        agent->set_position(currentPos);
    }
    else
    {
        // Pass complete
        agent->set_position(targetPos);
        agent->set_color(Vec3(0.0f, 1.0f, 1.0f)); // Cyan when received

        // Signal pass completion
        agent->get_blackboard().set_value("PassComplete", true);
        agent->get_blackboard().set_value("PassInProgress", false);
        agent->get_blackboard().set_value("BallWithShooter", true);

        on_success();
    }
}