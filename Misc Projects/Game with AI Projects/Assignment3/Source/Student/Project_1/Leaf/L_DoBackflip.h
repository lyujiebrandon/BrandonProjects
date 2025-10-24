#pragma once
#include "BehaviorNode.h"
#include "Misc/NiceTypes.h"

class L_DoBackflip : public BaseNode<L_DoBackflip>
{
public:
    L_DoBackflip();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    float flipTimer;
    float flipDuration;
    Vec3 originalPosition;
    Vec3 startPosition;
};