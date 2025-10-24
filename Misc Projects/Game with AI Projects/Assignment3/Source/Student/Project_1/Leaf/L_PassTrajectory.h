#pragma once
#include "BehaviorNode.h"

class L_PassTrajectory : public BaseNode<L_PassTrajectory>
{
public:
    L_PassTrajectory();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    bool passStarted;
    float passTimer;
    float passDuration;
    Vec3 startPos;
    Vec3 targetPos;
};