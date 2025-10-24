#pragma once
#include "BehaviorNode.h"
#include "Misc/NiceTypes.h"

class L_ReturnToStart : public BaseNode<L_ReturnToStart>
{
public:
    L_ReturnToStart();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    float returnTimer;
    float returnDuration;
    Vec3 currentPosition;
    Vec3 startPosition;
};