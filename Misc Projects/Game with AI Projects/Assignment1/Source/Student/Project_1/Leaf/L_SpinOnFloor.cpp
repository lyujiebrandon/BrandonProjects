#include "pch.h"
#include "L_SpinOnFloor.h"

L_SpinOnFloor::L_SpinOnFloor()
    : spinTimer(0.0f), spinDuration(3.0f), totalRotation(0.0f),
    spinCount(0), maxSpins(5) {}

void L_SpinOnFloor::on_enter()
{
    BehaviorNode::on_enter();
    spinTimer = 0.0f;
    totalRotation = 0.0f;
    spinCount = 0;
    spinPosition = agent->get_position();

    // Magenta color for spinning
    agent->set_color(Vec3(0.0f, 0.0f, 1.0f));
}

void L_SpinOnFloor::on_update(float dt)
{
    spinTimer += dt;

    // Fast spinning motion
    float spinSpeed = 8.0f; // Radians per second
    float deltaRotation = spinSpeed * dt;
    totalRotation += deltaRotation;

    // Count completed spins
    int currentSpins = (int)(totalRotation / (2.0f * M_PI));
    if (currentSpins > spinCount)
    {
        spinCount = currentSpins;
    }

    // Set rotation
    agent->set_yaw(totalRotation);

    // Stop after enough spins or time limit
    if (spinCount >= maxSpins || spinTimer >= spinDuration)
    {
        // Return to normal state
        Vec3 normalPos = spinPosition;
        agent->set_position(normalPos);
        agent->set_scaling(Vec3(1.0f, 1.0f, 1.0f));
        agent->set_yaw(0.0f); // Face forward
        agent->set_color(Vec3(1.0f, 0.0f, 1.0f)); // Final magenta
        on_success();
    }
}