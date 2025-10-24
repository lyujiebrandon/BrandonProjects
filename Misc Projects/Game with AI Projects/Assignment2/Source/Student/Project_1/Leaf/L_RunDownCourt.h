#pragma once
#include "BehaviorNode.h"
#include "Misc/NiceTypes.h"

class L_RunDownCourt : public BaseNode<L_RunDownCourt>
{
public:
    L_RunDownCourt();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    float runTimer;
    float runDuration;
    Vec3 startPosition;
    Vec3 targetPosition;
};