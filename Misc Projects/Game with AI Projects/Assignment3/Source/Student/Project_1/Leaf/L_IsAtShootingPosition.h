#pragma once
#include "BehaviorNode.h"
#include "Misc/NiceTypes.h"

class L_IsAtShootingPosition : public BaseNode<L_IsAtShootingPosition>
{
public:
    L_IsAtShootingPosition();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    Vec3 shootingPosition;
    bool positionSet = false;
};