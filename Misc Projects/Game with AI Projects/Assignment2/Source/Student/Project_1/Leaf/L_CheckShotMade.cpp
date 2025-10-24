#include "pch.h"
#include "L_CheckShotMade.h"

// Initialize static variables
bool L_CheckShotMade::globalShotMade = false;
float L_CheckShotMade::shotResultTimer = 0.0f;

L_CheckShotMade::L_CheckShotMade() {}

void L_CheckShotMade::on_enter()
{
    BehaviorNode::on_enter();
    hasCheckedShot = false;
    checkTimer = 0.0f;

    // Initialize blackboard values to ensure they exist
    auto& blackboard = agent->get_blackboard();

    // Set default values if they don't exist
    try {
        //blackboard.get_value<bool>("ShotResult");
        agent->get_blackboard().set_value("ShotResult", true);
        agent->get_blackboard().set_value("ShotTaken", true);
    }
    catch (...) {
        blackboard.set_value("ShotResult", false);
    }

    try {
        blackboard.get_value<bool>("ShotTaken");
    }
    catch (...) {
        blackboard.set_value("ShotTaken", false);
    }
}

void L_CheckShotMade::on_update(float dt)
{
    checkTimer += dt;

    // Update global timer
    if (globalShotMade)
    {
        shotResultTimer += dt;

        // Reset global shot after 5 seconds so fans stop celebrating
        if (shotResultTimer >= 5.0f)
        {
            globalShotMade = false;
            shotResultTimer = 0.0f;
        }
    }

    // Now we can safely get the values since we initialized them in on_enter()
    auto& blackboard = agent->get_blackboard();
    bool shotMade = blackboard.get_value<bool>("ShotResult");
    bool shotTaken = blackboard.get_value<bool>("ShotTaken");

    // Only consider it a made shot if both shot was taken AND made
    if (shotTaken && shotMade && !globalShotMade)
    {
        // New shot made! Set global flag
        globalShotMade = true;
        shotResultTimer = 0.0f;
    }

    // Check global shot status or timeout
    if (globalShotMade || checkTimer >= maxCheckTime)
    {
        if (globalShotMade)
        {
            on_success(); // Shot was made, trigger celebration
        }
        else
        {
            on_failure(); // No shot made, no celebration
        }
    }
}