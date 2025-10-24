#pragma once
#include "BehaviorNode.h"
#include "Misc/NiceTypes.h"


class L_LookAtHoop : public BaseNode<L_LookAtHoop>
{
public:
    L_LookAtHoop();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    Vec3 hoopPosition;

};

