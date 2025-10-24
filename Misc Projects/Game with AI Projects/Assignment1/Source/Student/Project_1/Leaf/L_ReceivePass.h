#pragma once
#include "BehaviorNode.h"

class L_ReceivePass : public BaseNode<L_ReceivePass>
{
public:
    L_ReceivePass();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    bool waitingForPass;
    float waitTimer;
    float maxWaitTime;
};