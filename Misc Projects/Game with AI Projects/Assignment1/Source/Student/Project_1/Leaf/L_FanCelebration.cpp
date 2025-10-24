#include "pch.h"
#include "L_FanCelebration.h"

L_FanCelebration::L_FanCelebration() {}

void L_FanCelebration::on_enter()
{
    BehaviorNode::on_enter();
    celebrationTimer = 0.0f;
    jumpTimer = 0.0f;
    isJumping = false;
    shotWasMade = false;

    // Store original position and color
    originalPosition = agent->get_position();
    originalY = originalPosition.y;
    originalColor = Vec3(1.0f, 1.0f, 1.0f); // Default white

    // Check if a shot was made (looking for global shot result)
    try {
        shotWasMade = agent->get_blackboard().get_value<bool>("ShotResult");
    }
    catch (...) {
        // Check if any agent has a successful shot result
        shotWasMade = false;
        agent->get_blackboard().set_value("ShotResult", false);
    }

    if (!shotWasMade)
    {
        // No celebration needed
        on_failure();
        return;
    }

    // Start celebration - change to team colors
    agent->set_color(Vec3(0.0f, 1.0f, 0.0f)); // Green for celebration
}

void L_FanCelebration::on_update(float dt)
{
    if (!shotWasMade)
    {
        on_failure();
        return;
    }

    celebrationTimer += dt;
    jumpTimer += dt;

    // Jumping animation
    if (jumpTimer >= jumpInterval)
    {
        jumpTimer = 0.0f;
        isJumping = !isJumping;
    }

    // Calculate jump position
    Vec3 currentPos = originalPosition;
    if (isJumping)
    {
        // Simple sine wave for smooth jumping motion
        float jumpProgress = jumpTimer / jumpInterval;
        float jumpOffset = jumpHeight * sin(jumpProgress * M_PI);
        currentPos.y = originalY + jumpOffset;
    }
    else
    {
        currentPos.y = originalY;
    }

    agent->set_position(currentPos);

    // Color animation - pulse between green and white
    float colorPulse = 0.5f + 0.5f * sin(celebrationTimer * 8.0f);
    Vec3 celebrationColor = Vec3(colorPulse, 1.0f, colorPulse);
    agent->set_color(celebrationColor);

    // Scale animation - fans get excited and grow slightly
    float scaleAnimation = 1.0f + 0.3f * sin(celebrationTimer * 6.0f);
    agent->set_scaling(Vec3(scaleAnimation, scaleAnimation, scaleAnimation));

    // End celebration
    if (celebrationTimer >= celebrationDuration)
    {
        // Reset to original state
        agent->set_position(originalPosition);
        agent->set_color(originalColor);
        agent->set_scaling(Vec3(1.0f, 1.0f, 1.0f));

        // Clear shot result so fans don't celebrate forever
        agent->get_blackboard().set_value("ShotResult", false);

        on_success();
    }
}