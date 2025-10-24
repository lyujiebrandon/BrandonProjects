#pragma once
#include "BehaviorNode.h"

class L_CheckShotTriggered : public BaseNode<L_CheckShotTriggered>
{
public:
    L_CheckShotTriggered();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    bool hasCheckedTrigger;
};