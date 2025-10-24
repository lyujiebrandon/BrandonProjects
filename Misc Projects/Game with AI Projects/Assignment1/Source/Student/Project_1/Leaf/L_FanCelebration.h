#pragma once
#include "BehaviorNode.h"
#include "Misc/NiceTypes.h"

class L_FanCelebration : public BaseNode<L_FanCelebration>
{
public:
    L_FanCelebration();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    float celebrationTimer = 0.0f;
    float celebrationDuration = 4.0f;
    float jumpTimer = 0.0f;
    float jumpInterval = 0.5f; // Jump every 0.5 seconds
    bool isJumping = false;
    float jumpHeight = 2.0f;
    float originalY = 0.0f;
    Vec3 originalPosition;
    Vec3 originalColor;
    bool shotWasMade = false;
};