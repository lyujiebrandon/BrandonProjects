#include <pch.h>
#include "L_PlaySwish.h"

void L_PlaySwish::on_enter()
{
	audioManager->PlaySoundEffect(L"Assets\\Audio\\Swish.wav");
	BehaviorNode::on_leaf_enter();
	on_success();
}