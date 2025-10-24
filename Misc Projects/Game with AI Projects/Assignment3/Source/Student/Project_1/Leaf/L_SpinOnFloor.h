#pragma once
#include "BehaviorNode.h"
#include "Misc/NiceTypes.h"

class L_SpinOnFloor : public BaseNode<L_SpinOnFloor>
{
public:
    L_SpinOnFloor();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    float spinTimer;
    float spinDuration;
    Vec3 spinPosition;
    float totalRotation;
    int spinCount;
    int maxSpins;
};