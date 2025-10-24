#include "pch.h"
#include "D_WaitForShotResult.h"

D_WaitForShotResult::D_WaitForShotResult() {}

void D_WaitForShotResult::on_enter()
{
    BehaviorNode::on_enter();
    waitTimer = 0.0f;
}

void D_WaitForShotResult::on_update(float dt)
{
    waitTimer += dt;
     
    // Check if shot result is available
    bool shotTaken = agent->get_blackboard().get_value<bool>("ShotTaken");

    if (shotTaken || waitTimer >= maxWaitTime)
    {
        // Execute child node
        BehaviorNode* child = children.front();
        child->tick(dt);

        if (child->succeeded())
        {
            on_success();
        }
        else if (child->failed())
        {
            on_failure();
        }
    }
    // Otherwise keep waiting
}