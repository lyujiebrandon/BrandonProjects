#include "pch.h"
#include "L_CheckTimeRemaining.h"

L_CheckTimeRemaining::L_CheckTimeRemaining() {}

void L_CheckTimeRemaining::on_enter()
{
    BehaviorNode::on_enter();

    // Initialize the value if it doesn't exist
    
        agent->get_blackboard().set_value("GameTimeRemaining", 3.0f);
    
}

void L_CheckTimeRemaining::on_update(float dt)
{
    // Get the current time remaining (we know it exists now)
    float timeRemaining = agent->get_blackboard().get_value<float>("GameTimeRemaining");

    // Decrease time each update
    timeRemaining -= dt;
    agent->get_blackboard().set_value("GameTimeRemaining", timeRemaining);

    if (timeRemaining <= timeThreshold && timeRemaining > 0)
    {
        on_success();
    }
    else
    {
        on_failure();
    }
}