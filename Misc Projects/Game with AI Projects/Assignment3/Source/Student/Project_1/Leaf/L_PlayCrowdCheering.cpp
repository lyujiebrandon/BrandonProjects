#include <pch.h>
#include "L_PlayCrowdCheering.h"

void L_PlayCrowdCheering::on_enter()
{
	audioManager->PlaySoundEffect(L"Assets\\Audio\\CrowdCheering.wav");
	BehaviorNode::on_leaf_enter();
	on_success();
}