#pragma once
#include "BehaviorNode.h"

class L_WaitForShot : public BaseNode<L_WaitForShot>
{
public:
    L_WaitForShot();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    float waitTimer;
    float maxWaitTime;
};