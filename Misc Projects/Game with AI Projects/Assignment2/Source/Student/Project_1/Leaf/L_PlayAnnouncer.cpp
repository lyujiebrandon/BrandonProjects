#include <pch.h>
#include "L_PlayAnnouncer.h"

void L_PlayAnnouncer::on_enter()
{
	audioManager->PlaySoundEffect(L"Assets\\Audio\\announcer.wav");
	BehaviorNode::on_leaf_enter();
	on_success();
}