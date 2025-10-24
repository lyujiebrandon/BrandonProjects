#pragma once
#include "BehaviorNode.h"

class L_CompleteLanding : public BaseNode<L_CompleteLanding>
{
public:
    L_CompleteLanding();

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    bool landingComplete;
    float landingTimer;

    void determineShotOutcome();
    void celebrateSuccess();
    void handleMiss(const Vec3& currentPos, const Vec3& targetPos);
};