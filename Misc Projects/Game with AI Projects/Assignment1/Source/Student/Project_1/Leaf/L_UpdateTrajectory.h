#pragma once
#include "BehaviorNode.h"
#include "Misc/NiceTypes.h"

class L_UpdateTrajectory : public BaseNode<L_UpdateTrajectory>
{
public:
    L_UpdateTrajectory();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    float gravity;
    Vec3 startPos;
    Vec3 targetPos;
    Vec3 initialVel;
    float currentTime;
    float maxTime;
    bool dataInitialized;

    void initializeData();
    Vec3 calculateCurrentPosition(float time);
};