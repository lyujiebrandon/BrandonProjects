#include "pch.h"
#include "L_AimedShot.h"
#include "Agent/AgentOrganizer.h"


L_AimedShot::L_AimedShot()
    : shotTimer(0.0f)
    , shotDuration(1.5f)  // Aimed shots take longer
    , shotTaken(false)
    , trajectoryStarted(false)
    , basketball(nullptr)
    , trajectoryProgress(0.0f)
    , arcHeight(8.0f)
{
}

void L_AimedShot::on_enter()
{
    BehaviorNode::on_enter();
    shotTimer = 0.0f;
    shotTaken = false;
    trajectoryStarted = false;
    trajectoryProgress = 0.0f;

    // Find the basketball
    basketball = findBasketball();

    // Set up trajectory positions
    startPos = agent->get_position();
    startPos.y += 2.0f; // Release height
    targetPos = Vec3(50.0f, 30.0f, 50.0f); // Hoop position
}

void L_AimedShot::on_update(float dt)
{
    shotTimer += dt;

    // Aiming phase
    if (!shotTaken && shotTimer < shotDuration * 0.8f)
    {
        // Player is still aiming - could add aiming animation here
        return;
    }

    // Release the shot
    if (!shotTaken && shotTimer >= shotDuration * 0.8f)
    {
        startBallTrajectory();
        shotTaken = true;
    }

    // Update ball trajectory during flight
    if (shotTaken && trajectoryStarted)
    {
        updateBallPosition(dt);
    }

    // Complete the shot
    if (shotTimer >= shotDuration + 2.0f) // Extra time for ball flight
    {
        // Determine shot success
        bool shotMade = (rand() % 100) < 85; // 85% for aimed shots
        agent->get_blackboard().set_value("ShotResult", shotMade);
        agent->get_blackboard().set_value("ShotTaken", true);
        on_success();
    }
}

void L_AimedShot::startBallTrajectory()
{
    if (basketball && !trajectoryStarted)
    {
        trajectoryStarted = true;
        trajectoryProgress = 0.0f;

        // Set trajectory start and target positions
        Vec3 shooterPos = agent->get_position();
        shooterPos.y += 2.0f; // Release height
        Vec3 hoopPos = Vec3(50.0f, 30.0f, 50.0f);

        // Cast to BehaviorAgent to access blackboard
        BehaviorAgent* behaviorBasketball = dynamic_cast<BehaviorAgent*>(basketball);
        if (behaviorBasketball)
        {
            // Store in basketball's blackboard as individual floats
            behaviorBasketball->get_blackboard().set_value("BallStartPosX", shooterPos.x);
            behaviorBasketball->get_blackboard().set_value("BallStartPosY", shooterPos.y);
            behaviorBasketball->get_blackboard().set_value("BallStartPosZ", shooterPos.z);

            behaviorBasketball->get_blackboard().set_value("BallTargetPosX", hoopPos.x);
            behaviorBasketball->get_blackboard().set_value("BallTargetPosY", hoopPos.y);
            behaviorBasketball->get_blackboard().set_value("BallTargetPosZ", hoopPos.z);

            // Trigger trajectory
            behaviorBasketball->get_blackboard().set_value("StartTrajectory", true);
        }

        // Store trajectory info in shooter's blackboard
        agent->get_blackboard().set_value("BallInFlight", true);
    }
}

void L_AimedShot::updateBallPosition(float dt)
{
    if (!basketball) return;

    trajectoryProgress += dt / 2.0f; // 2 second flight time

    if (trajectoryProgress >= 1.0f)
    {
        trajectoryProgress = 1.0f;
        basketball->set_position(targetPos);
        agent->get_blackboard().set_value("BallInFlight", false);
        return;
    }

    // Calculate current ball position with parabolic arc
    Vec3 currentPos;
    currentPos.x = startPos.x + (targetPos.x - startPos.x) * trajectoryProgress;
    currentPos.z = startPos.z + (targetPos.z - startPos.z) * trajectoryProgress;

    // Parabolic Y component for realistic arc
    float baseHeight = startPos.y + (targetPos.y - startPos.y) * trajectoryProgress;
    float arcOffset = arcHeight * 4.0f * trajectoryProgress * (1.0f - trajectoryProgress);
    currentPos.y = baseHeight + arcOffset;

    basketball->set_position(currentPos);
}


// Define the static variable
BehaviorAgent* L_AimedShot::globalBasketball = nullptr;

Agent* L_AimedShot::findBasketball()
{
    return globalBasketball;
}

