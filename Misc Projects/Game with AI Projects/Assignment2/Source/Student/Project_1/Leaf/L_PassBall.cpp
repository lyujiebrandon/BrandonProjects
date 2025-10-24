#include "pch.h"
#include "L_PassBall.h"

Agent* L_PassBall::globalBasketball = nullptr;

L_PassBall::L_PassBall()
    : passStarted(false)
    , passTimer(0.0f)
    , passDuration(1.5f)
    , basketball(nullptr)
{}

void L_PassBall::on_enter()
{
    BehaviorNode::on_enter();
    passStarted = false;
    passTimer = 0.0f;

    // Find basketball
    basketball = findBasketball();

    // Get passer position (this agent)
    startPos = agent->get_position();
    startPos.y += 1.5f; // Release height for pass

    // Get shooter position from blackboard
    try {
        targetPos.x = agent->get_blackboard().get_value<float>("ShooterPosX");
        targetPos.y = agent->get_blackboard().get_value<float>("ShooterPosY") + 1.5f; // Chest height
        targetPos.z = agent->get_blackboard().get_value<float>("ShooterPosZ");
    }
    catch (...) {
        // Default shooter position if not found
        targetPos = Vec3(35.0f, 1.5f, 35.0f);
        agent->get_blackboard().set_value("ShooterPosX", 35.0f);
        agent->get_blackboard().set_value("ShooterPosY", 0.0f);
        agent->get_blackboard().set_value("ShooterPosZ", 35.0f);
    }
}

void L_PassBall::on_update(float dt)
{
    if (!passStarted)
    {
        startPassTrajectory();
        passStarted = true;
    }

    passTimer += dt;

    // Update ball position during pass
    if (basketball && passTimer < passDuration)
    {
        updatePassPosition(dt);
    }

    // Complete pass
    if (passTimer >= passDuration)
    {
        if (basketball)
        {
            basketball->set_position(targetPos);
            basketball->set_color(Vec3(0.0f, 1.0f, 1.0f)); // Cyan when pass complete
        }

        // Signal pass completion
        agent->get_blackboard().set_value("PassComplete", true);
        agent->get_blackboard().set_value("BallWithShooter", true);

        // Reset passer color
        //agent->set_color(Vec3(0.0f, 0.0f, 1.0f)); // Back to blue

        on_success();
    }
}

void L_PassBall::startPassTrajectory()
{
    if (basketball)
    {
        basketball->set_position(startPos);
        //basketball->set_color(Vec3(1.0f, 0.0f, 1.0f)); // Magenta during pass

        // Signal pass started
        agent->get_blackboard().set_value("PassInProgress", true);
        agent->get_blackboard().set_value("BallWithShooter", false);

        // Visual feedback for passer
        agent->set_color(Vec3(0.0f, 1.0f, 0.0f)); // Green when passing
    }
}

void L_PassBall::updatePassPosition(float dt)
{
    float progress = passTimer / passDuration;

    // Linear interpolation for X and Z
    Vec3 currentPos;
    currentPos.x = startPos.x + (targetPos.x - startPos.x) * progress;
    currentPos.z = startPos.z + (targetPos.z - startPos.z) * progress;

    // Slight arc for realistic pass
    float baseHeight = startPos.y + (targetPos.y - startPos.y) * progress;
    float arcHeight = 2.0f; // Small arc for pass
    float arcOffset = arcHeight * 4.0f * progress * (1.0f - progress);
    currentPos.y = baseHeight + arcOffset;

    basketball->set_position(currentPos);
}

Agent* L_PassBall::findBasketball()
{
    return globalBasketball;
}