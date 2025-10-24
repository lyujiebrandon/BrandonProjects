#pragma once
#include "BehaviorNode.h"

class D_MouseTriggerOnce : public BaseNode<D_MouseTriggerOnce>
{
public:
    D_MouseTriggerOnce();

    // Static variable to track if ANY agent has been triggered
    static bool globalSequenceTriggered;
    static bool globalSequenceCompleted;

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;
    virtual void on_exit() override;

private:
    bool hasBeenTriggered;
    bool isWaitingForClick;
    bool childExecuted;
    float waitTimer;
    float maxWaitTime;
};