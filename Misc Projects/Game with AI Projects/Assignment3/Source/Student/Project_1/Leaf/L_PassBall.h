#pragma once
#include "BehaviorNode.h"
#include "Misc/NiceTypes.h"
#include "Agent/CameraAgent.h"

class L_PassBall : public BaseNode<L_PassBall>
{
public:
    L_PassBall();

    static Agent* globalBasketball;

protected:
    virtual void on_enter() override;
    virtual void on_update(float dt) override;

private:
    bool passStarted;
    float passTimer;
    float passDuration;
    Vec3 startPos;
    Vec3 targetPos;
    Agent* basketball;

    void startPassTrajectory();
    void updatePassPosition(float dt);
    Agent* findBasketball();
};