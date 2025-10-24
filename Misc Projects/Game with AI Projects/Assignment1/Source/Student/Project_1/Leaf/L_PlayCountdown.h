#pragma once
#include "BehaviorNode.h"

class L_PlayCountdown : public BaseNode<L_PlayCountdown>
{
protected:
    virtual void on_enter() override;
};