#include "pch.h"
#include "L_IsAtShootingPosition.h"

L_IsAtShootingPosition::L_IsAtShootingPosition() {}

void L_IsAtShootingPosition::on_enter()
{
    BehaviorNode::on_enter();

    // Set the shooting position (could be from blackboard)
    shootingPosition = Vec3(50.0f, 0.0f, 0.0f); // Three-point line position
    positionSet = true;
}

void L_IsAtShootingPosition::on_update(float dt)
{
    if (!positionSet)
    {
        on_failure();
        return;
    }

    Vec3 currentPos = agent->get_position();
    float distance = Vec3::Distance(currentPos, shootingPosition);

    if (distance < 0.5f) // Close enough
    {
        agent->set_movement_speed(0.0f);
        on_success();
    }
    else
    {
        // Move towards shooting position
        agent->move_toward_point(shootingPosition, dt);
    }
}