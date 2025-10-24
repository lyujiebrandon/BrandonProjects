#include "pch.h"
#include "L_DoBackflip.h"

L_DoBackflip::L_DoBackflip()
    : flipTimer(0.0f), flipDuration(1.5f) {}

void L_DoBackflip::on_enter()
{
    BehaviorNode::on_enter();
    flipTimer = 0.0f;
    startPosition = agent->get_position();
    originalPosition = startPosition;

    // Bright green for backflip excitement
    agent->set_color(Vec3(0.0f, 0.0f, 1.0f));
}

void L_DoBackflip::on_update(float dt)
{
    flipTimer += dt;
    float progress = flipTimer / flipDuration;

    if (progress < 1.0f)
    {
        // Backflip motion - high arc with rotation
        Vec3 flipPos = startPosition;

        // High jump arc
        flipPos.y += 10.0f * sin(progress * M_PI);

        // Slight backward movement during flip
        flipPos.z -= 3.0f * progress;

        agent->set_position(flipPos);

        // Full rotation during flip
        float rotation = progress * 2.0f * M_PI;
        agent->set_pitch(rotation);

        // Dynamic scaling for flip effect
        float scale = 0.7f + 0.6f * sin(progress * M_PI);
        agent->set_scaling(Vec3(scale, scale, scale));

        //// Color flashing during flip
        //float colorFlash = sin(progress * M_PI * 6.0f) > 0 ? 1.0f : 0.5f;
        //agent->set_color(Vec3(0.0f, colorFlash, 0.0f));
    }
    else
    {
        // Landing - reset rotation and scaling
        Vec3 landingPos = startPosition;
        landingPos.z -= 3.0f; // Final position after flip

        agent->set_position(landingPos);
        agent->set_scaling(Vec3(1.0f, 1.0f, 1.0f));
        agent->set_yaw(0.0f);
        agent->set_color(Vec3(0.0f, 1.0f, 0.0f)); // Solid green

        on_success();
    }
}