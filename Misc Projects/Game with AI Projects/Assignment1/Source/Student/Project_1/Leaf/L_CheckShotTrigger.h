#pragma once
#include "BehaviorNode.h"

class L_CheckShotTrigger : public BaseNode<L_CheckShotTrigger>
{
public:
    L_CheckShotTrigger();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;
};