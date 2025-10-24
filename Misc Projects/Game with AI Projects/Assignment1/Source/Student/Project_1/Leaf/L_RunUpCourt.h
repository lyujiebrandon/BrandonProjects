#pragma once
#include "BehaviorNode.h"
#include "Misc/NiceTypes.h"

class L_RunUpCourt : public BaseNode<L_RunUpCourt>
{
public:
    L_RunUpCourt();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    float runTimer;
    float runDuration;
    Vec3 startPosition;
    Vec3 targetPosition;
};