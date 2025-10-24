#include "pch.h"
#include "L_CompleteLanding.h"

L_CompleteLanding::L_CompleteLanding() : landingComplete(false), landingTimer(0.0f) {}

void L_CompleteLanding::on_enter()
{
    BehaviorNode::on_enter();
    landingComplete = false;
    landingTimer = 0.0f;
}

void L_CompleteLanding::on_update(float dt)
{
    landingTimer += dt;

    if (!landingComplete)
    {
        determineShotOutcome();
        landingComplete = true;
    }

    // Extended pause for landing effect
    if (landingTimer >= 2.0f)
    {
        agent->get_blackboard().set_value("StartTrajectory", false);
        agent->get_blackboard().set_value("TrajectoryActive", false);
        agent->set_color(Vec3(1.0f, 0.5f, 0.0f)); // Reset to orange
        on_success();
    }
}

void L_CompleteLanding::determineShotOutcome()
{
    Vec3 currentPos = agent->get_position();

    // Get target position
    Vec3 targetPos;
    try {
        targetPos.x = agent->get_blackboard().get_value<float>("TrajectoryTargetPosX");
        targetPos.y = agent->get_blackboard().get_value<float>("TrajectoryTargetPosY");
        targetPos.z = agent->get_blackboard().get_value<float>("TrajectoryTargetPosZ");
    }
    catch (...) {
        targetPos.x = 100.0f;
        targetPos.y = 30.0f;
        targetPos.z = 50.0f;
    }

    // Calculate distance for shot detection
    float horizontalDistance = sqrt(
        (currentPos.x - targetPos.x) * (currentPos.x - targetPos.x) +
        (currentPos.z - targetPos.z) * (currentPos.z - targetPos.z)
    );

    bool shotMade = horizontalDistance < 6.0f;

   
    if (shotMade)
    {
        
        Vec3 finalPos;
        finalPos.x = targetPos.x;        
        finalPos.y = 25.0f;              
        finalPos.z = targetPos.z - 5.0f; 

        agent->set_position(finalPos);
        agent->set_color(Vec3(1.0f, 0.5f, 0.0f));
    }
    else
    {
        
        Vec3 missPos;
        missPos.x = targetPos.x + 5.0f; 
        missPos.y = 10.0;                
        missPos.z = targetPos.z + 3.0f;  

        agent->set_position(missPos);
        agent->set_color(Vec3(1.0f, 0.0f, 0.0f)); 
    }

    agent->get_blackboard().set_value("ShotResult", shotMade);
}