#include "pch.h"
#include "L_ReturnToStart.h"

L_ReturnToStart::L_ReturnToStart()
    : returnTimer(0.0f), returnDuration(1.5f) {}

void L_ReturnToStart::on_enter()
{
    BehaviorNode::on_enter();
    returnTimer = 0.0f;
    currentPosition = agent->get_position();

    // Return to original mascot starting position (sideline)
    startPosition = Vec3(10.0f, 0.0f, 10.0f);

    agent->set_color(Vec3(0.0f, 0.0f, 1.0f));
}

void L_ReturnToStart::on_update(float dt)
{
    returnTimer += dt;
    float progress = returnTimer / returnDuration;

    if (progress < 1.0f)
    {
        // Smooth movement back to start
        Vec3 returnPos = currentPosition + (startPosition - currentPosition) * progress;

        // Gentle bouncing during return
        float bounceHeight = 0.5f * sin(progress * M_PI); // Single bounce arc
        returnPos.y += bounceHeight;

        agent->set_position(returnPos);

        // Face toward starting position
        Vec3 direction = startPosition - currentPosition;
        if (direction.x != 0 || direction.z != 0)
        {
            float angle = atan2(direction.x, direction.z);
            agent->set_yaw(angle);
        }

        // Gentle scaling animation
        float scale = 1.0f + 0.1f * sin(progress * M_PI);
        agent->set_scaling(Vec3(scale, scale, scale));

       
    }
    else
    {
        // Celebration complete - return to neutral state
        agent->set_position(startPosition);
        agent->set_scaling(Vec3(1.0f, 1.0f, 1.0f));
        agent->set_yaw(0.0f);
        agent->set_color(Vec3(0.8f, 0.8f, 0.8f)); // Neutral gray
        on_success();
    }
}