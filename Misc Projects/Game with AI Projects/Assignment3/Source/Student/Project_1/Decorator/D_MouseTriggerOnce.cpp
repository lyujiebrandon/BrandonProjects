#include "pch.h"
#include "D_MouseTriggerOnce.h"
#include "Agent/BehaviorAgent.h"

// Initialize static variables
bool D_MouseTriggerOnce::globalSequenceTriggered = false;
bool D_MouseTriggerOnce::globalSequenceCompleted = false;

D_MouseTriggerOnce::D_MouseTriggerOnce()
    : hasBeenTriggered(false)
    , isWaitingForClick(true)
    , childExecuted(false)
    , waitTimer(0.0f)
    , maxWaitTime(0.1f)
{}

void D_MouseTriggerOnce::on_enter()
{
    BehaviorNode::on_enter();

    if (globalSequenceCompleted)
    {
        on_failure();
        return;
    }

    waitTimer = 0.0f;
    childExecuted = false;

    isWaitingForClick = !globalSequenceTriggered;

    if (isWaitingForClick)
    {
        static bool shooterWaiting = false;
        static bool ballWaiting = false;
        static bool fanWaiting = false;

        
        Vec3 pos = agent->get_position();
        if (pos.x < 40 && !shooterWaiting) 
        {
            agent->set_color(Vec3(1.0f, 1.0f, 0.0f)); // Yellow when waiting
            shooterWaiting = true;
        }
        else if (pos.x >= 40 && pos.x < 60 && !ballWaiting) // Ball position
        {
            agent->set_color(Vec3(1.0f, 0.8f, 0.0f)); // Orange when waiting
            ballWaiting = true;
        }
        else if (pos.x >= 60 && !fanWaiting) 
        {
            agent->set_color(Vec3(1.0f, 1.0f, 1.0f)); 
            fanWaiting = true;
        }
    }
}

void D_MouseTriggerOnce::on_update(float dt)
{
    waitTimer += dt;

    if (globalSequenceCompleted)
    {
        on_failure();
        return;
    }

    if (!globalSequenceTriggered && waitTimer > maxWaitTime)
    {
        const auto leftMouseState = InputHandler::get_current_state(MouseButtons::LEFT);

        if (leftMouseState == InputHandler::InputState::PRESSED)
        {
            globalSequenceTriggered = true;
            isWaitingForClick = false;
            hasBeenTriggered = true;
            waitTimer = 0.0f;

            agent->set_color(Vec3(0.0f, 1.0f, 0.0f)); // Green when triggered
        }
    }

    if (globalSequenceTriggered && !childExecuted)
    {
        BehaviorNode* child = children.front();
        child->tick(dt);

        if (child->succeeded())
        {
            childExecuted = true;
            agent->set_color(Vec3(1.0f, 1.0f, 1.0f)); 
            on_success();
        }
        else if (child->failed())
        {
            childExecuted = true;
            agent->set_color(Vec3(1.0f, 0.0f, 0.0f)); // Red when failed
            on_failure();
        }
    }
    else if (!globalSequenceTriggered)
    {

        agent->set_color(Vec3(1.0f, 1.0f, 1.0f));
    }
}

void D_MouseTriggerOnce::on_exit()
{
    if (!children.empty())
    {
        children.front()->set_status(NodeStatus::READY);
    }
}