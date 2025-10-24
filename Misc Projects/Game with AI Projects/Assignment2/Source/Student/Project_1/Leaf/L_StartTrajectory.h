#pragma once
#include "BehaviorNode.h"
#include "Misc/NiceTypes.h"

class L_StartTrajectory : public BaseNode<L_StartTrajectory>
{
public:
    L_StartTrajectory();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    Vec3 startPosition;
    Vec3 targetPosition;
    Vec3 initialVelocity;
    bool trajectoryInitialized;

    void calculatePhysics();
};