#pragma once
#include "BehaviorNode.h"

class L_CelebrationSequence : public BaseNode<L_CelebrationSequence>
{
public:
    L_CelebrationSequence();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    float celebrationTimer = 0.0f;
    float celebrationDuration = 3.0f;
};