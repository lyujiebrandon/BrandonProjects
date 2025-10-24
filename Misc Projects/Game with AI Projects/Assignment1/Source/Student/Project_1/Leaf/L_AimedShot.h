#pragma once
#include "BehaviorNode.h"

class L_AimedShot : public BaseNode<L_AimedShot>
{
public:
    L_AimedShot();

    // Static reference to basketball (set in setup)
    static BehaviorAgent* globalBasketball;


protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    float shotTimer;
    float shotDuration;
    bool shotTaken;
    bool trajectoryStarted;

    Agent* basketball;
    Vec3 startPos;
    Vec3 targetPos;
    float trajectoryProgress;
    float arcHeight;

    void startBallTrajectory();
    void updateBallPosition(float dt);
    Agent* findBasketball();
};