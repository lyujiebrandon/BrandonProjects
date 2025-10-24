#pragma once
#include "BehaviorNode.h"

class D_WaitForShotResult : public BaseNode<D_WaitForShotResult>
{
public:
    D_WaitForShotResult();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    float waitTimer = 0.0f;
    float maxWaitTime = 2.0f;
};