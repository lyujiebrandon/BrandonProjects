#include "pch.h"
#include "L_CelebrationSequence.h"

L_CelebrationSequence::L_CelebrationSequence() {}

void L_CelebrationSequence::on_enter()
{
    BehaviorNode::on_enter();
    celebrationTimer = 0.0f;

    // Check if shot was actually made
    bool shotMade = agent->get_blackboard().get_value<bool>("ShotResult");
    if (!shotMade)
    {
        on_failure();
        return;
    }
}

void L_CelebrationSequence::on_update(float dt)
{
    celebrationTimer += dt;

    // Celebration animation/behavior
    if (celebrationTimer < 1.0f)
    {
        // Jump animation
        agent->set_color(Vec3(1, 1, 1)); 
    }
    else if (celebrationTimer < 2.0f)
    {
        agent->set_scaling(Vec3(1.7f, 1.7f, 1.7f));
        agent->set_yaw(PI/4);
        
    }
    else if (celebrationTimer < celebrationDuration)
    {
        // Return to normal
        agent->set_scaling(Vec3(1.7f, 1.7f, 1.7f));
        
    }

    if (celebrationTimer >= celebrationDuration)
    {
        agent->set_color(Vec3(1, 1, 1)); // Reset color
        on_success();
    }
}