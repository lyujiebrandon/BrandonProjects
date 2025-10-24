#include "pch.h"
#include "L_StartTrajectory.h"

L_StartTrajectory::L_StartTrajectory() : trajectoryInitialized(false) {}

void L_StartTrajectory::on_enter()
{
    BehaviorNode::on_enter();
    trajectoryInitialized = false;
}

void L_StartTrajectory::on_update(float dt)
{
    if (!trajectoryInitialized)
    {
        // Get trajectory parameters with direct try-catch
        try {
            startPosition.x = agent->get_blackboard().get_value<float>("BallStartPosX");
            startPosition.y = agent->get_blackboard().get_value<float>("BallStartPosY") + 7.0f;
            startPosition.z = agent->get_blackboard().get_value<float>("BallStartPosZ");

            targetPosition.x = agent->get_blackboard().get_value<float>("BallTargetPosX");
            targetPosition.y = agent->get_blackboard().get_value<float>("BallTargetPosY");
            targetPosition.z = agent->get_blackboard().get_value<float>("BallTargetPosZ");
        }
        catch (...) {
            // Use default positions if not set
            startPosition = agent->get_position();
            startPosition.y += 2.0f;
            targetPosition = Vec3(50.0f, 30.0f, 50.0f);

            // Store defaults
            agent->get_blackboard().set_value("BallStartPosX", startPosition.x);
            agent->get_blackboard().set_value("BallStartPosY", startPosition.y);
            agent->get_blackboard().set_value("BallStartPosZ", startPosition.z);
            agent->get_blackboard().set_value("BallTargetPosX", targetPosition.x);
            agent->get_blackboard().set_value("BallTargetPosY", targetPosition.y);
            agent->get_blackboard().set_value("BallTargetPosZ", targetPosition.z);
        }

        calculatePhysics();

        // Store trajectory data
        agent->get_blackboard().set_value("TrajectoryStartPosX", startPosition.x);
        agent->get_blackboard().set_value("TrajectoryStartPosY", startPosition.y);
        agent->get_blackboard().set_value("TrajectoryStartPosZ", startPosition.z);  

        agent->get_blackboard().set_value("TrajectoryTargetPosX", targetPosition.x);
        agent->get_blackboard().set_value("TrajectoryTargetPosY", targetPosition.y);
        agent->get_blackboard().set_value("TrajectoryTargetPosZ", targetPosition.z);

        agent->get_blackboard().set_value("TrajectoryTime", 0.0f);
        agent->get_blackboard().set_value("MaxFlightTime", 5.39f);
        agent->get_blackboard().set_value("TrajectoryActive", true);

        // Visual feedback
        agent->set_color(Vec3(1.0f, 1.0f, 0.0f)); // Yellow when starting

        trajectoryInitialized = true;
    }

    // Move to start position
    agent->set_position(startPosition);
    on_success();
}

void L_StartTrajectory::calculatePhysics()
{
    // Calculate physics (same as before)
    Vec3 displacement = targetPosition - startPosition;
    float horizontalDistance = sqrt(displacement.x * displacement.x + displacement.z * displacement.z);

    if (horizontalDistance < 5.0f) {
        horizontalDistance = 25.0f;
    }

    float gravity = -9.81f;
    float launchAngle = 60.0f * M_PI / 180.0f;
    float speed = sqrt((horizontalDistance * abs(gravity)) / sin(2 * launchAngle));
    speed *= 1.05f;

    if (speed < 20.0f) {
        speed = 25.0f;
    }

    float horizontalSpeed = speed * cos(launchAngle);
    float verticalSpeed = speed * sin(launchAngle);

    Vec3 direction = displacement;
    direction.y = 0;
    float dirLength = sqrt(direction.x * direction.x + direction.z * direction.z);
    if (dirLength > 0) {
        direction.x /= dirLength;
        direction.z /= dirLength;
    }

    initialVelocity.x = direction.x * horizontalSpeed;
    initialVelocity.z = direction.z * horizontalSpeed;
    initialVelocity.y = verticalSpeed;

    // Store velocity
    agent->get_blackboard().set_value("InitialVelocityX", initialVelocity.x);
    agent->get_blackboard().set_value("InitialVelocityY", initialVelocity.y);
    agent->get_blackboard().set_value("InitialVelocityZ", initialVelocity.z);
}