#include <pch.h>
#include "L_PlayCountdown.h"

void L_PlayCountdown::on_enter()
{
	audioManager->PlaySoundEffect(L"Assets\\Audio\\Countdown.wav");
	BehaviorNode::on_leaf_enter();
	on_success();
}