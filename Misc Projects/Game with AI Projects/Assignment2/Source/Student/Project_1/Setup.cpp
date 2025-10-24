#include <pch.h>
#include "Projects/ProjectOne.h"
#include "Agent/CameraAgent.h"

void ProjectOne::setup()
{

    // Create an agent (using the default "Agent::AgentModel::Man" model)
    //auto man = agents->create_behavior_agent("ExampleAgent", BehaviorTreeTypes::Example);

    // You can change properties here or at runtime from a behavior tree leaf node
    // Look in Agent.h for all of the setters, like these:
    /* man->set_color(Vec3(1, 0, 1));
     man->set_scaling(Vec3(7,7,7));
     man->set_position(Vec3(100, 0, 100));*/



    // Create an agent with a different 3D model:
    // 1. (optional) Add a new 3D model to the framework other than the ones provided:
    //    A. Find a ".sdkmesh" model or use https://github.com/walbourn/contentexporter
    //       to convert fbx files (many end up corrupted in this process, so good luck!)
    //    B. Add a new AgentModel enum for your model in Agent.h (like the existing Man or Tree).
    // 2. Register the new model with the engine, so it associates the file path with the enum
    //    A. Here we are registering all of the extra models that already come in the package.
    Agent::add_model("Assets\\tree.sdkmesh", Agent::AgentModel::Tree);
    Agent::add_model("Assets\\car.sdkmesh", Agent::AgentModel::Car);
    Agent::add_model("Assets\\bird.sdkmesh", Agent::AgentModel::Bird);
    Agent::add_model("Assets\\ball.sdkmesh", Agent::AgentModel::Ball);
    Agent::add_model("Assets\\hut.sdkmesh", Agent::AgentModel::Hut);
    // 3. Create the agent, giving it the correct AgentModel type.
    //auto tree = agents->create_behavior_agent("ExampleAgent2", BehaviorTreeTypes::Example, Agent::AgentModel::Tree);

    // 4. (optional) You can also set the pitch of the model, if you want it to be rotated differently
    //tree->set_pitch(PI / 2);
    // 5. (optional) Set other aspects to make it start out correctly
    //tree->set_color(Vec3(0, 0.5, 0));   // Set the tree to green

    // You can technically load any map you want, even create your own map file,
    // but behavior agents won't actually avoid walls or anything special, unless you code
    // that yourself (that's the realm of project 2)
    terrain->goto_map(0);

    // You can also enable the pathing layer and set grid square colors as you see fit.
    // Works best with map 0, the completely blank map
    terrain->pathLayer.set_enabled(true);
    terrain->pathLayer.set_value(0, 0, Colors::Red);

    // Get terrain dimensions for proper positioning
    int mapWidth = terrain->get_map_width();
    int mapHeight = terrain->get_map_height();
    float worldSize = terrain->mapSizeInWorld;

    


    /***********************************************************************/
    // Create basketball hoop 
    /***********************************************************************/
    // Calculate center of the map
    Vec3 centerPos = terrain->get_world_position(mapHeight / 2, mapWidth / 2);

    // Create multiple fans in the crowd
    int backBoard = 10;
    float spacing = 2.0f; // Distance between each model

    //backboard 1

    for (int i = 0; i < backBoard; i++)
    {
        auto hoop = agents->create_behavior_agent("Hoop", BehaviorTreeTypes::Idle, Agent::AgentModel::Man);

        // Calculate position relative to center, spread them out side by side
        Vec3 position = centerPos;
        position.x += (i - backBoard / 2.0f) * spacing + 10.0f; // Center them around centerPos
        position.y += 33.0f;
        position.z += 45.0f;
        hoop->set_position(position);

        // Give them different colors
        float colorVariation = (float)i / backBoard;
        hoop->set_color(Vec3(0.5f, 0.5f, 0.5f));

        hoop->set_scaling(Vec3(2, 2, 2));

        hoop->set_roll(PI / 2);
    }


    for (int i = 0; i < backBoard; i++)
    {
        auto hoop = agents->create_behavior_agent("Hoop", BehaviorTreeTypes::Idle, Agent::AgentModel::Man);

        // Calculate position relative to center, spread them out side by side
        Vec3 position = centerPos;
        position.x += (i - backBoard / 2.0f) * spacing + 10.0f; // Center them around centerPos
        position.y += 30.0f;
        position.z += 45.0f;
        hoop->set_position(position);

        // Give them different colors
        float colorVariation = (float)i / backBoard;
        hoop->set_color(Vec3(0.5f, 0.5f, 0.5f));

        hoop->set_scaling(Vec3(2, 2, 2));

        hoop->set_roll(PI / 2);
    }

    for (int i = 0; i < backBoard; i++)
    {
        auto hoop = agents->create_behavior_agent("Hoop", BehaviorTreeTypes::Idle, Agent::AgentModel::Man);

        // Calculate position relative to center, spread them out side by side
        Vec3 position = centerPos;
        position.x += (i - backBoard / 2.0f) * spacing + 10.0f; // Center them around centerPos
        position.y += 27.0f;
        position.z += 45.0f;
        hoop->set_position(position);

        // Give them different colors
        float colorVariation = (float)i / backBoard;
        hoop->set_color(Vec3(0.5f, 0.5f, 0.5f));

        hoop->set_scaling(Vec3(2, 2, 2));

        hoop->set_roll(PI / 2);
    }

    auto hoopPillar = agents->create_behavior_agent("Hoop", BehaviorTreeTypes::Idle, Agent::AgentModel::Man);

    // Calculate position relative to center, spread them out side by side
    Vec3 position = centerPos;
    position.y += 0.0f;
    position.z += 45.0f;
    hoopPillar->set_position(position);
    hoopPillar->set_scaling(Vec3(1, 4, 1));
  
   
    // Create tight circle where models are touching
    int count = 15;  // Fewer models for tighter formation
    float modelWidth = 2.0f;   // Approximate width of model
    float modelScale = 0.5f;
    float actualModelWidth = modelWidth * modelScale;

    // Calculate radius for tight formation
    float radius = (count * actualModelWidth) / (2.0f * M_PI);

    for (int i = 0; i < count; i++)
    {
        auto fan = agents->create_behavior_agent("Fan", BehaviorTreeTypes::Idle, Agent::AgentModel::Man);

        // Calculate angle for this position
        float angle = (float)i / count * 2.0f * M_PI;

        // Calculate position
        Vec3 position = centerPos;
        position.x += cos(angle) * radius;
        position.y += 28.0f;
        position.z += sin(angle) * radius + 41.0f;

        fan->set_position(position);

        // Face tangent to circle (so they're oriented head-to-feet)
        float tangentAngle = angle + M_PI / 2.0f;
        fan->set_yaw(tangentAngle);

        // Flip the model upside down (feet facing up)
        fan->set_pitch(M_PI);  // 180 degrees rotation around X-axis

        fan->set_color(Vec3(1.0f, 1.0f, 1.0f));
        fan->set_scaling(Vec3(modelScale, modelScale, modelScale));
       
    }


    /***********************************************************************/
    // Basketball and Shooter Setup
    /***********************************************************************/

    // Calculate actual hoop rim position (center of your hoop structure)
    Vec3 hoopRimPosition = centerPos;
    hoopRimPosition.x += 0.0f; // Same X as hoop
    hoopRimPosition.y += 10.0f; // Height of hoop rim (middle of your backboard)
    hoopRimPosition.z += 47.0f; // Same Z offset as hoop

    Vec3 shootingPosition;
    shootingPosition.x = 50.0f; // Position shooter 15 units back from center
    shootingPosition.y = 0.0f;   // Ground level
    shootingPosition.z += 0.0f; // Slightly forward


    // Create basketball
    auto basketball = agents->create_behavior_agent("Basketball", BehaviorTreeTypes::BallTrajectory, Agent::AgentModel::Ball);
    basketball->set_color(Vec3(1.0f, 0.5f, 0.0f));
    basketball->set_scaling(Vec3(0.4, 0.4, 0.4));
    basketball->set_position(Vec3(shootingPosition.x, 10.0f, shootingPosition.z)); // Start near shooter


    // Create shooter
    auto shooter = agents->create_behavior_agent("Shooter", BehaviorTreeTypes::Shooter, Agent::AgentModel::Man);
    shooter->set_color(Vec3(1.0f, 1.0f, 1.0f));
    shooter->set_scaling(Vec3(1.7f, 1.7f, 1.7f));
    shooter->set_position(shootingPosition);

  
    // INITIALIZE ALL BLACKBOARD VALUES
    // Shooter blackboard
    shooter->get_blackboard().set_value("GameTimeRemaining", 5.0f);
    shooter->get_blackboard().set_value("ShotTaken", false);
    shooter->get_blackboard().set_value("ShotResult", false);
    shooter->get_blackboard().set_value("DefenderNearby", false);
    shooter->get_blackboard().set_value("BallInFlight", false);

    
    // Initialize all blackboard values
    basketball->get_blackboard().set_value("PassComplete", false);
    basketball->get_blackboard().set_value("PassInProgress", false);
    basketball->get_blackboard().set_value("BallWithShooter", false);

    Vec3 shooterPos = shooter->get_position();

    // Also set in basketball's blackboard for coordination
    basketball->get_blackboard().set_value("ShooterPosX", shooterPos.x);
    basketball->get_blackboard().set_value("ShooterPosY", shooterPos.y);
    basketball->get_blackboard().set_value("ShooterPosZ", shooterPos.z);

    // Basketball blackboard
    basketball->get_blackboard().set_value("StartTrajectory", false);
    basketball->get_blackboard().set_value("TrajectoryActive", false);
    basketball->get_blackboard().set_value("ShotResult", false);
    basketball->get_blackboard().set_value("TrajectoryTime", 0.0f);
    basketball->get_blackboard().set_value("MaxFlightTime", 3.0f); // Longer flight time

    // Ball starting position (near shooter)
    basketball->get_blackboard().set_value("BallStartPosX", shootingPosition.x);
    basketball->get_blackboard().set_value("BallStartPosY", 2.0f); // Release height
    basketball->get_blackboard().set_value("BallStartPosZ", shootingPosition.z);

    // Ball target position (your hoop rim)
    basketball->get_blackboard().set_value("BallTargetPosX", hoopRimPosition.x );
    basketball->get_blackboard().set_value("BallTargetPosY", hoopRimPosition.y);
    basketball->get_blackboard().set_value("BallTargetPosZ", hoopRimPosition.z );

    // Trajectory positions (same as ball positions initially)
    basketball->get_blackboard().set_value("TrajectoryStartPosX", shootingPosition.x);
    basketball->get_blackboard().set_value("TrajectoryStartPosY", 2.0f);
    basketball->get_blackboard().set_value("TrajectoryStartPosZ", shootingPosition.z);

    basketball->get_blackboard().set_value("TrajectoryTargetPosX", hoopRimPosition.x );
    basketball->get_blackboard().set_value("TrajectoryTargetPosY", hoopRimPosition.y);
    basketball->get_blackboard().set_value("TrajectoryTargetPosZ", hoopRimPosition.z );

    // Initialize velocities (will be calculated by physics)
    basketball->get_blackboard().set_value("InitialVelocityX", 0.0f);
    basketball->get_blackboard().set_value("InitialVelocityY", 0.0f);
    basketball->get_blackboard().set_value("InitialVelocityZ", 0.0f);



    /***********************************************************************/
    // Fans 
    /***********************************************************************/
   
    // Create multiple back row fans in the crowd
    int numFansback = 20;
    for (int i = 0; i < numFansback; i++)
    {
        auto fan = agents->create_behavior_agent("fanName", BehaviorTreeTypes::FanCelebration, Agent::AgentModel::Man);

        // Position them in a row
        fan->set_position(Vec3(100, 0, i * 3 + 30));

        // Give them different colors
        float colorVariation = (float)i / numFansback;
        fan->set_color(Vec3(colorVariation, 1.0f - colorVariation, 0.5f));
       


        fan->set_scaling(Vec3(1.2, 1.2, 1.2));

        fan->set_yaw(-PI / 2);
    }

    // Create multiple front row fans in the crowd
    int numFansfront = 19;
    for (int i = 0; i < numFansfront; i++)
    {
        auto fan = agents->create_behavior_agent("fanName", BehaviorTreeTypes::FanCelebration, Agent::AgentModel::Man);

        // Position them in a row
        fan->set_position(Vec3(95, 0, i * 3 + 31));

        // Give them different colors
        float colorVariation = (float)i / numFansfront;
        fan->set_color(Vec3(colorVariation, 1.0f - colorVariation, 0.5f));
 

        fan->set_scaling(Vec3(1.2, 1.2, 1.2));

        fan->set_yaw(-PI / 2);
    }


    // Create multiple back row fans in the crowd
    for (int i = 0; i < numFansback; i++)
    {
        auto fan = agents->create_behavior_agent("fanName", BehaviorTreeTypes::FanCelebration, Agent::AgentModel::Man);

        // Position them in a row
        fan->set_position(Vec3(5, 0, i * 3 + 30));

        // Give them different colors
        float colorVariation = (float)i / numFansback;
        fan->set_color(Vec3(colorVariation, 1.0f - colorVariation, 0.5f));


        fan->set_scaling(Vec3(1.2, 1.2, 1.2));

        fan->set_yaw(PI / 2);
    }

    // Create multiple front row fans in the crowd
    for (int i = 0; i < numFansfront; i++)
    {
        auto fan = agents->create_behavior_agent("fanName", BehaviorTreeTypes::FanCelebration, Agent::AgentModel::Man);

        // Position them in a row
        fan->set_position(Vec3(0, 0, i * 3 + 31));

        // Give them different colors
        float colorVariation = (float)i / numFansfront;
        fan->set_color(Vec3(colorVariation, 1.0f - colorVariation, 0.5f));


        fan->set_scaling(Vec3(1.2, 1.2, 1.2));

        fan->set_yaw(PI / 2);
    }

    /***********************************************************************/
   // Mascot
   /***********************************************************************/

    auto mascot = agents->create_behavior_agent("Mascot", BehaviorTreeTypes::Mascot, Agent::AgentModel::Man);
    mascot->set_position(Vec3(10.0f, 0.0f, 10.0f)); // Sideline position
    mascot->set_color(Vec3(0.8f, 0.8f, 0.8f)); // Start neutral gray
    mascot->set_scaling(Vec3(1.2f, 1.2f, 1.2f)); // Slightly larger than normal



    // Camera position can be modified from this default
    auto camera = agents->get_camera_agent();
    camera->set_position(Vec3(-62.0f, 85.0f, terrain->mapSizeInWorld * 0.5f));
    camera->set_pitch(0.610865); // 35 degrees


        

    // Sound control (these sound functions can be kicked off in a behavior tree node - see the example in L_PlaySound.cpp)
    audioManager->SetVolume(0.5f);
    audioManager->PlaySoundEffect(L"Assets\\Audio\\retro.wav");
    // Uncomment for example on playing music in the engine (must be .wav)
    // audioManager->PlayMusic(L"Assets\\Audio\\motivate.wav");
    // audioManager->PauseMusic(...);
    // audioManager->ResumeMusic(...);
    // audioManager->StopMusic(...);



   
   
}