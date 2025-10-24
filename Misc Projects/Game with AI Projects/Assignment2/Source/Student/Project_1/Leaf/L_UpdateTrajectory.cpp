#include "pch.h"
#include "L_UpdateTrajectory.h"

L_UpdateTrajectory::L_UpdateTrajectory()
    : gravity(-9.81f)
    , currentTime(0.0f)
    , dataInitialized(false) {}

void L_UpdateTrajectory::on_enter()
{
    BehaviorNode::on_enter();
    dataInitialized = false;
    currentTime = 0.0f;
}

void L_UpdateTrajectory::on_update(float dt)
{
    if (!dataInitialized)
    {
        initializeData();
    }

    currentTime += dt;

    bool trajectoryActive = true;
    try {
        trajectoryActive = agent->get_blackboard().get_value<bool>("TrajectoryActive");
    }
    catch (...) {
        agent->get_blackboard().set_value("TrajectoryActive", true);
        trajectoryActive = true;
    }

    if (!trajectoryActive || currentTime >= maxTime)
    {
        on_success();
        return;
    }

    Vec3 currentPos = calculateCurrentPosition(currentTime);
    agent->set_position(currentPos);

    // FIXED: Keep basketball orange during flight
    agent->set_color(Vec3(1.0f, 0.5f, 0.0f)); // Stay orange

    agent->get_blackboard().set_value("TrajectoryTime", currentTime);

    float distanceToTarget = sqrt(
        (currentPos.x - targetPos.x) * (currentPos.x - targetPos.x) +
        (currentPos.z - targetPos.z) * (currentPos.z - targetPos.z)
    );

    if ((distanceToTarget < 5.0f && currentPos.y <= targetPos.y + 2.0f && currentTime > 2.0f) ||
        currentTime >= maxTime)
    {
        agent->get_blackboard().set_value("TrajectoryActive", false);
        on_success();
    }
}

void L_UpdateTrajectory::initializeData()
{
    // Initialize start position with direct try-catch
    try {
        startPos.x = agent->get_blackboard().get_value<float>("TrajectoryStartPosX");
        startPos.y = agent->get_blackboard().get_value<float>("TrajectoryStartPosY");
        startPos.z = agent->get_blackboard().get_value<float>("TrajectoryStartPosZ");
    }
    catch (...) {
        startPos = agent->get_position();
        agent->get_blackboard().set_value("TrajectoryStartPosX", startPos.x);
        agent->get_blackboard().set_value("TrajectoryStartPosY", startPos.y);
        agent->get_blackboard().set_value("TrajectoryStartPosZ", startPos.z);
    }

    // Initialize target position
    try {
        targetPos.x = agent->get_blackboard().get_value<float>("TrajectoryTargetPosX");
        targetPos.y = agent->get_blackboard().get_value<float>("TrajectoryTargetPosY");
        targetPos.z = agent->get_blackboard().get_value<float>("TrajectoryTargetPosZ");
    }
    catch (...) {
        targetPos.x = 50.0f;
        targetPos.y = 30.0f;
        targetPos.z = 50.0f;
        agent->get_blackboard().set_value("TrajectoryTargetPosX", targetPos.x);
        agent->get_blackboard().set_value("TrajectoryTargetPosY", targetPos.y);
        agent->get_blackboard().set_value("TrajectoryTargetPosZ", targetPos.z);
    }

    // Initialize velocity
    try {
        initialVel.x = agent->get_blackboard().get_value<float>("InitialVelocityX");
        initialVel.y = agent->get_blackboard().get_value<float>("InitialVelocityY");
        initialVel.z = agent->get_blackboard().get_value<float>("InitialVelocityZ");
    }
    catch (...) {
        initialVel.x = 10.0f;
        initialVel.y = 20.0f;
        initialVel.z = 15.0f;
        agent->get_blackboard().set_value("InitialVelocityX", initialVel.x);
        agent->get_blackboard().set_value("InitialVelocityY", initialVel.y);
        agent->get_blackboard().set_value("InitialVelocityZ", initialVel.z);
    }

    // Initialize max time
    try {
        maxTime = agent->get_blackboard().get_value<float>("MaxFlightTime");
    }
    catch (...) {
        maxTime = 7.0f;
        agent->get_blackboard().set_value("MaxFlightTime", maxTime);
    }

    dataInitialized = true;
}

Vec3 L_UpdateTrajectory::calculateCurrentPosition(float time)
{
    Vec3 position;
    position.x = startPos.x + initialVel.x * time;
    position.z = startPos.z + initialVel.z * time;
    position.y = startPos.y + initialVel.y * time + 0.5f * gravity * time * time;
    return position;
}