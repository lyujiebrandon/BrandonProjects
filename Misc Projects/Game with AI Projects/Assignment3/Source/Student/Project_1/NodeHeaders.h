#pragma once

// Include all node headers in this file

// Example Control Flow Nodes
#include "ControlFlow/C_ParallelSequencer.h"
#include "ControlFlow/C_RandomSelector.h"
#include "ControlFlow/C_Selector.h"
#include "ControlFlow/C_Sequencer.h"

// Student Control Flow Nodes


// Example Decorator Nodes
#include "Decorator/D_Delay.h"
#include "Decorator/D_InvertedRepeater.h"
#include "Decorator/D_RepeatFourTimes.h"

// Student Decorator Nodes
#include "Decorator/D_WaitForShotResult.h"
#include "Decorator/D_RepeatTwoTimes.h"
#include "Decorator/D_MouseTriggerOnce.h"

// Example Leaf Nodes
#include "Leaf/L_CheckMouseClick.h"
#include "Leaf/L_Idle.h"
#include "Leaf/L_MoveToFurthestAgent.h"
#include "Leaf/L_MoveToMouseClick.h"
#include "Leaf/L_MoveToRandomPosition.h"
#include "Leaf/L_PlaySound.h"

// Student Leaf Nodes
#include "Leaf/L_IsAtShootingPosition.h"
#include "Leaf/L_CheckTimeRemaining.h"
#include "Leaf/L_LookAtHoop.h"
#include "Leaf/L_AimedShot.h"
#include "Leaf/L_CelebrationSequence.h"

#include "Leaf/L_CheckShotTriggered.h"
#include "Leaf/L_StartTrajectory.h"
#include "Leaf/L_UpdateTrajectory.h"
#include "Leaf/L_CompleteLanding.h"

#include "Leaf/L_PlaySwish.h"
#include "Leaf/L_PlayCountdown.h"
#include "Leaf/L_PlayAnnouncer.h"
#include "Leaf/L_PlayCrowdCheering.h"

#include "Leaf/L_FanCelebration.h"
#include "Leaf/L_CheckShotMade.h"

#include "Leaf/L_DoBackflip.h"
#include "Leaf/L_RunUpCourt.h"
#include "Leaf/L_RunDownCourt.h"
#include "Leaf/L_SpinOnFloor.h"
#include "Leaf/L_ReturnToStart.h"

