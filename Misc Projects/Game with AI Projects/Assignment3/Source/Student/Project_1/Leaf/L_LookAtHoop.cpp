#include "pch.h"
#include "L_LookAtHoop.h"

L_LookAtHoop::L_LookAtHoop() {}

void L_LookAtHoop::on_enter()
{
    BehaviorNode::on_enter();
    hoopPosition = Vec3(50.0f, 30.0f, 50.0f); // Hoop position
}

void L_LookAtHoop::on_update(float dt)
{
    Vec3 agentPos = agent->get_position();
    Vec3 direction = hoopPosition - agentPos;
    direction.y = 0; // Keep on horizontal plane
    direction.Normalize();

    // Calculate target yaw angle
    float targetYaw = atan2(direction.x, direction.z);
    float currentYaw = agent->get_yaw();

    // Calculate angle difference
    float angleDiff = targetYaw - currentYaw;

    // Handle angle wrapping (-π to π)
    while (angleDiff > M_PI) angleDiff -= 2.0f * M_PI;
    while (angleDiff < -M_PI) angleDiff += 2.0f * M_PI;

    // Check if we're close enough (within 0.1 radians ≈ 5.7 degrees)
    if (abs(angleDiff) < 0.1f)
    {
        on_success();
    }
    else
    {
        // Rotate towards target
        float rotationSpeed = 3.0f; // radians per second
        float rotationDirection = (angleDiff > 0) ? 1.0f : -1.0f;
        float rotationAmount = rotationDirection * rotationSpeed * dt;

        // Don't overshoot
        if (abs(rotationAmount) > abs(angleDiff))
        {
            rotationAmount = angleDiff;
        }

        float newYaw = currentYaw + rotationAmount;
        agent->set_yaw(newYaw);
    }
}