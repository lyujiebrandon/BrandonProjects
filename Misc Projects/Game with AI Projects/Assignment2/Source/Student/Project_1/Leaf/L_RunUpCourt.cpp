#include "pch.h"
#include "L_RunUpCourt.h"

L_RunUpCourt::L_RunUpCourt()
    : runTimer(0.0f), runDuration(3.5f) {}

void L_RunUpCourt::on_enter()
{
    BehaviorNode::on_enter();
    runTimer = 0.0f;
    startPosition = agent->get_position();

    // Target: Run toward the hoop end of court
    targetPosition = Vec3(10.0f, 0.0f, 80.0f);

    // Blue color for running up court
    agent->set_color(Vec3(0.0f, 0.0f, 1.0f));
}

void L_RunUpCourt::on_update(float dt)
{
    runTimer += dt;
    float progress = runTimer / runDuration;

    if (progress < 1.0f)
    {
        // Linear movement toward target
        Vec3 currentPos = startPosition + (targetPosition - startPosition) * progress;

        // Add bouncing running animation
        float bounceHeight = 1.5f * abs(sin(runTimer * 12.0f)); // Fast bouncing
        currentPos.y += bounceHeight;

        agent->set_position(currentPos);

        // Face running direction
        Vec3 direction = targetPosition - startPosition;
        float angle = atan2(direction.x, direction.z);
        agent->set_yaw(angle);

        // Running scale animation
        float runScale = 0.8f + 0.4f * abs(sin(runTimer * 10.0f));
        agent->set_scaling(Vec3(runScale, 1.0f, runScale));

        // Color pulsing while running
        float colorPulse = 0.5f + 0.5f * sin(runTimer * 8.0f);
        agent->set_color(Vec3(0.0f, 0.0f, colorPulse));
    }
    else
    {
        // Reached target
        agent->set_position(targetPosition);
        agent->set_scaling(Vec3(1.0f, 1.0f, 1.0f));
        agent->set_color(Vec3(0.0f, 0.0f, 1.0f)); // Solid blue
        on_success();
    }
}