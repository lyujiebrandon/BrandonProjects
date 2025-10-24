#pragma once
#include "BehaviorNode.h"

class L_CheckShotMade : public BaseNode<L_CheckShotMade>
{
public:
    L_CheckShotMade();

    // Static variable to track global shot success
    static bool globalShotMade;
    static float shotResultTimer;

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    bool hasCheckedShot = false;
    float checkTimer = 0.0f;
    float maxCheckTime = 0.5f; // Check for 0.5 seconds
};