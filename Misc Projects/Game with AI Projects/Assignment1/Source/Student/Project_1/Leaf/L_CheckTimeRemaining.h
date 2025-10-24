#pragma once
#include "BehaviorNode.h"

class L_CheckTimeRemaining : public BaseNode<L_CheckTimeRemaining>
{
public:
    L_CheckTimeRemaining();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    float timeThreshold = 3.0f; // 3 seconds remaining
};