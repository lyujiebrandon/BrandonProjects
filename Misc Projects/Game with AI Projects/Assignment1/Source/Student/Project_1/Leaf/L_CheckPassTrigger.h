#pragma once
#include "BehaviorNode.h"

class L_CheckPassTrigger : public BaseNode<L_CheckPassTrigger>
{
public:
    L_CheckPassTrigger();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;
};