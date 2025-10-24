#include <pch.h>
#include "Terrain/TerrainAnalysis.h"
#include "Terrain/MapMath.h"
#include "Agent/AStarAgent.h"
#include "Terrain/MapLayer.h"
#include "Projects/ProjectThree.h"

#include <iostream>
#include <algorithm>
#include <cmath>

bool ProjectThree::implemented_fog_of_war() const // extra credit
{
    return false;
}

float distance_to_closest_wall(int row, int col)
{
    /*
        Check the euclidean distance from the given cell to every other wall cell,
        with cells outside the map bounds treated as walls, and return the smallest
        distance.  Make use of the is_valid_grid_position and is_wall member
        functions in the global terrain to determine if a cell is within map bounds
        and a wall, respectively.
    */

    float minDistance = FLT_MAX;

    // Get map dimensions
    int mapHeight = terrain->get_map_height();
    int mapWidth = terrain->get_map_width();

    // Check all cells in the map
    for (int r = 0; r < mapHeight; ++r)
    {
        for (int c = 0; c < mapWidth; ++c)
        {
            // Check if this cell is a wall or if it's outside bounds (treated as wall)
            bool isWall = false;

            if (!terrain->is_valid_grid_position(r, c))
            {
                isWall = true; // Outside bounds = wall
            }
            else if (terrain->is_wall(r, c))
            {
                isWall = true; // Actual wall
            }

            if (isWall)
            {
                // Calculate euclidean distance
                float dx = static_cast<float>(col - c);
                float dy = static_cast<float>(row - r);
                float distance = std::sqrt(dx * dx + dy * dy);

                if (distance < minDistance)
                {
                    minDistance = distance;
                }
            }
        }
    }

    // Also check cells just outside the map bounds
    for (int r = -1; r <= mapHeight; ++r)
    {
        for (int c = -1; c <= mapWidth; ++c)
        {
            if (!terrain->is_valid_grid_position(r, c))
            {
                float dx = static_cast<float>(col - c);
                float dy = static_cast<float>(row - r);
                float distance = std::sqrt(dx * dx + dy * dy);

                if (distance < minDistance)
                {
                    minDistance = distance;
                }
            }
        }
    }

    return minDistance;
}

bool is_clear_path(int row0, int col0, int row1, int col1)
{
    /*
        Two cells (row0, col0) and (row1, col1) are visible to each other if a line
        between their centerpoints doesn't intersect the four boundary lines of every
        wall cell.  You should puff out the four boundary lines by a very tiny amount
        so that a diagonal line passing by the corner will intersect it.  Make use of the
        line_intersect helper function for the intersection test and the is_wall member
        function in the global terrain to determine if a cell is a wall or not.
    */

    // Create line segment from center of first cell to center of second cell
    Vec2 line0P0(static_cast<float>(col0) + 0.5f, static_cast<float>(row0) + 0.5f);
    Vec2 line0P1(static_cast<float>(col1) + 0.5f, static_cast<float>(row1) + 0.5f);

    // Only check walls in the bounding box of the two points
    int minRow = std::min(row0, row1);
    int maxRow = std::max(row0, row1);
    int minCol = std::min(col0, col1);
    int maxCol = std::max(col0, col1);

    const float epsilon = 0.001f; // Small amount to "puff out" wall boundaries

    // Check each wall cell in the bounding box
    for (int r = minRow; r <= maxRow; ++r)
    {
        for (int c = minCol; c <= maxCol; ++c)
        {
            if (terrain->is_valid_grid_position(r, c) && terrain->is_wall(r, c))
            {
                // Check intersection with all four edges of the wall cell
                // Puff out the boundaries slightly
                float left = static_cast<float>(c) - epsilon;
                float right = static_cast<float>(c + 1) + epsilon;
                float top = static_cast<float>(r) - epsilon;
                float bottom = static_cast<float>(r + 1) + epsilon;

                // Four edges of the wall cell
                Vec2 topLeft(left, top);
                Vec2 topRight(right, top);
                Vec2 bottomLeft(left, bottom);
                Vec2 bottomRight(right, bottom);

                // Check intersection with each edge
                if (line_intersect(line0P0, line0P1, topLeft, topRight) ||      // Top edge
                    line_intersect(line0P0, line0P1, topRight, bottomRight) ||  // Right edge
                    line_intersect(line0P0, line0P1, bottomRight, bottomLeft) || // Bottom edge
                    line_intersect(line0P0, line0P1, bottomLeft, topLeft))       // Left edge
                {
                    return false; // Line is blocked
                }
            }
        }
    }

    return true; // No intersection found, path is clear
}

void analyze_openness(MapLayer<float>& layer)
{
    /*
        Mark every cell in the given layer with the value 1 / (d * d),
        where d is the distance to the closest wall or edge.  Make use of the
        distance_to_closest_wall helper function.  Walls should not be marked.
    */

    int mapHeight = terrain->get_map_height();
    int mapWidth = terrain->get_map_width();

    for (int row = 0; row < mapHeight; ++row)
    {
        for (int col = 0; col < mapWidth; ++col)
        {
            // Don't mark walls
            if (terrain->is_wall(row, col))
            {
                continue;
            }

            float distance = distance_to_closest_wall(row, col);
            if (distance > 0.0f)
            {
                float openness = 1.0f / (distance * distance);
                layer.set_value(row, col, openness);
            }
        }
    }
}

void analyze_visibility(MapLayer<float>& layer)
{
    /*
        Mark every cell in the given layer with the number of cells that
        are visible to it, divided by 160 (a magic number that looks good).  Make sure
        to cap the value at 1.0 as well.

        Two cells are visible to each other if a line between their centerpoints doesn't
        intersect the four boundary lines of every wall cell.  Make use of the is_clear_path
        helper function.
    */

    int mapHeight = terrain->get_map_height();
    int mapWidth = terrain->get_map_width();

    for (int row = 0; row < mapHeight; ++row)
    {
        for (int col = 0; col < mapWidth; ++col)
        {
            // Don't analyze walls
            if (terrain->is_wall(row, col))
            {
                continue;
            }

            int visibleCells = 0;

            // Check visibility to all other cells
            for (int otherRow = 0; otherRow < mapHeight; ++otherRow)
            {
                for (int otherCol = 0; otherCol < mapWidth; ++otherCol)
                {
                    // Don't count walls as visible cells
                    if (terrain->is_wall(otherRow, otherCol))
                    {
                        continue;
                    }

                    if (is_clear_path(row, col, otherRow, otherCol))
                    {
                        visibleCells++;
                    }
                }
            }

            // Divide by magic number and cap at 1.0
            float visibility = static_cast<float>(visibleCells) / 160.0f;
            visibility = std::min(visibility, 1.0f);

            layer.set_value(row, col, visibility);
        }
    }
}

void analyze_visible_to_cell(MapLayer<float>& layer, int row, int col)
{
    /*
        For every cell in the given layer mark it with 1.0
        if it is visible to the given cell, 0.5 if it isn't visible but is next to a visible cell,
        or 0.0 otherwise.

        Two cells are visible to each other if a line between their centerpoints doesn't
        intersect the four boundary lines of every wall cell.  Make use of the is_clear_path
        helper function.
    */

    int mapHeight = terrain->get_map_height();
    int mapWidth = terrain->get_map_width();

    // First, reset all values to 0.0
    for (int r = 0; r < mapHeight; ++r)
    {
        for (int c = 0; c < mapWidth; ++c)
        {
            layer.set_value(r, c, 0.0f);
        }
    }

    // Mark all visible cells with 1.0
    for (int r = 0; r < mapHeight; ++r)
    {
        for (int c = 0; c < mapWidth; ++c)
        {
            if (!terrain->is_wall(r, c) && is_clear_path(row, col, r, c))
            {
                layer.set_value(r, c, 1.0f);
            }
        }
    }

    // Mark cells adjacent to visible cells with 0.5 (hide and shoot spots)
    for (int r = 0; r < mapHeight; ++r)
    {
        for (int c = 0; c < mapWidth; ++c)
        {
            // Skip if already marked as visible or is a wall
            if (layer.get_value(r, c) > 0.0f || terrain->is_wall(r, c))
            {
                continue;
            }

            // Check 8 neighbors for visibility, but be strict about diagonal connections through walls
            bool hasVisibleNeighbor = false;
            for (int dr = -1; dr <= 1; ++dr)
            {
                for (int dc = -1; dc <= 1; ++dc)
                {
                    if (dr == 0 && dc == 0) continue; // Skip self

                    int nr = r + dr;
                    int nc = c + dc;

                    if (terrain->is_valid_grid_position(nr, nc) &&
                        !terrain->is_wall(nr, nc) &&
                        layer.get_value(nr, nc) == 1.0f)
                    {
                        // For diagonal neighbors, check that we can actually move there
                        // without cutting through wall corners
                        if (dr != 0 && dc != 0) // Diagonal movement
                        {
                            // Check if the two adjacent cardinal directions are clear
                            // This prevents "cutting corners" through walls
                            bool cardinalPathClear = true;

                            // Check horizontal path (same row as current cell)
                            if (terrain->is_valid_grid_position(r, nc))
                            {
                                if (terrain->is_wall(r, nc))
                                {
                                    cardinalPathClear = false;
                                }
                            }

                            // Check vertical path (same column as current cell)  
                            if (cardinalPathClear && terrain->is_valid_grid_position(nr, c))
                            {
                                if (terrain->is_wall(nr, c))
                                {
                                    cardinalPathClear = false;
                                }
                            }

                            // Only consider this diagonal neighbor if both cardinal paths are clear
                            if (cardinalPathClear)
                            {
                                hasVisibleNeighbor = true;
                                break;
                            }
                        }
                        else // Cardinal direction (horizontal or vertical)
                        {
                            hasVisibleNeighbor = true;
                            break;
                        }
                    }
                }
                if (hasVisibleNeighbor) break;
            }

            if (hasVisibleNeighbor)
            {
                layer.set_value(r, c, 0.5f);
            }
        }
    }
}

void analyze_agent_vision(MapLayer<float>& layer, const Agent* agent)
{
    /*
        For every cell in the given layer that is visible to the given agent,
        mark it as 1.0, otherwise don't change the cell's current value.

        You must consider the direction the agent is facing.  All of the agent data is
        in three dimensions, but to simplify you should operate in two dimensions, the XZ plane.

        Take the dot product between the view vector and the vector from the agent to the cell,
        both normalized, and compare the cosines directly instead of taking the arccosine to
        avoid introducing floating-point inaccuracy (larger cosine means smaller angle).

        Give the agent a field of view slighter larger than 180 degrees.

        Two cells are visible to each other if a line between their centerpoints doesn't
        intersect the four boundary lines of every wall cell.  Make use of the is_clear_path
        helper function.
    */

    const Vec3& agentPos = agent->get_position();
    Vec3 agentForward = agent->get_forward_vector();

    // Convert agent position to grid coordinates
    GridPos agentGrid = terrain->get_grid_position(agentPos);

    // Use only XZ plane (ignore Y)
    Vec2 agentForward2D(agentForward.x, agentForward.z);
    agentForward2D.Normalize();

    int mapHeight = terrain->get_map_height();
    int mapWidth = terrain->get_map_width();

    // Field of view slightly larger than 180 degrees
    // For 180 degrees, we want dot product >= 0 (cos(90°) = 0)
    // For slightly larger than 180 degrees, use a small negative value
    const float fovCosine = -0.1f; // About 186 degrees (cos(93°) ≈ -0.052)

    for (int row = 0; row < mapHeight; ++row)
    {
        for (int col = 0; col < mapWidth; ++col)
        {
            // Skip walls
            if (terrain->is_wall(row, col))
            {
                continue;
            }

            // Get world position of cell
            Vec3 cellWorldPos = terrain->get_world_position(row, col);

            // Calculate direction vector from agent to cell (XZ plane only)
            Vec2 toCell(cellWorldPos.x - agentPos.x, cellWorldPos.z - agentPos.z);

            // Skip if too close (avoid division by zero)
            if (toCell.LengthSquared() < 0.01f)
            {
                // If very close to agent, always visible
                if (is_clear_path(agentGrid.row, agentGrid.col, row, col))
                {
                    layer.set_value(row, col, 1.0f);
                }
                continue;
            }

            toCell.Normalize();

            // Check if within field of view using dot product
            float dotProduct = agentForward2D.Dot(toCell);

            if (dotProduct >= fovCosine)
            {
                // Within FOV, check line of sight
                if (is_clear_path(agentGrid.row, agentGrid.col, row, col))
                {
                    layer.set_value(row, col, 1.0f);
                }
            }
        }
    }
}

void propagate_solo_occupancy(MapLayer<float>& layer, float decay, float growth)
{
    /*
        For every cell in the given layer:

            1) Get the value of each neighbor and apply decay factor
            2) Keep the highest value from step 1
            3) Linearly interpolate from the cell's current value to the value from step 2
               with the growing factor as a coefficient.  Make use of the lerp helper function.
            4) Store the value from step 3 in a temporary layer.
               A float[40][40] will suffice, no need to dynamically allocate or make a new MapLayer.

        After every cell has been processed into the temporary layer, write the temporary layer into
        the given layer;
    */

    int mapHeight = terrain->get_map_height();
    int mapWidth = terrain->get_map_width();

    // Temporary storage
    float tempLayer[40][40];

    // Process each cell
    for (int row = 0; row < mapHeight; ++row)
    {
        for (int col = 0; col < mapWidth; ++col)
        {
            // Skip walls - they don't participate in propagation
            if (terrain->is_wall(row, col))
            {
                tempLayer[row][col] = 0.0f;
                continue;
            }

            float maxDecayedValue = 0.0f;
            float currentValue = layer.get_value(row, col);

            // Check all 8 neighbors plus self
            for (int dr = -1; dr <= 1; ++dr)
            {
                for (int dc = -1; dc <= 1; ++dc)
                {
                    int nr = row + dr;
                    int nc = col + dc;

                    float neighborValue = 0.0f;

                    // Only get value if it's a valid position and NOT a wall
                    if (terrain->is_valid_grid_position(nr, nc) && !terrain->is_wall(nr, nc))
                    {
                        // Check if there's a clear path between current cell and neighbor
                        // This ensures propagation goes around walls, not through them
                        if (is_clear_path(row, col, nr, nc))
                        {
                            neighborValue = layer.get_value(nr, nc);
                        }
                        // If path is blocked by walls, neighborValue stays 0.0f
                    }
                    // If it's a wall or invalid position, neighborValue stays 0.0f

                    // Calculate distance (1 for cardinal, sqrt(2) for diagonal)
                    float distance = (dr == 0 || dc == 0) ? 1.0f : std::sqrt(2.0f);

                    // Apply decay formula: neighbor_value * e^(-decay * distance)
                    float decayedValue = neighborValue * std::exp(-decay * distance);

                    if (decayedValue > maxDecayedValue)
                    {
                        maxDecayedValue = decayedValue;
                    }
                }
            }

            // Lerp from current value to max decayed value
            float newValue = lerp(currentValue, maxDecayedValue, growth);
            tempLayer[row][col] = newValue;
        }
    }

    // Copy temp layer back to original layer
    for (int row = 0; row < mapHeight; ++row)
    {
        for (int col = 0; col < mapWidth; ++col)
        {
            // Don't overwrite walls - keep them at 0
            if (!terrain->is_wall(row, col))
            {
                layer.set_value(row, col, tempLayer[row][col]);
            }
        }
    }
}

void normalize_solo_occupancy(MapLayer<float>& layer)
{
    /*
        Determine the maximum value in the given layer, and then divide the value
        for every cell in the layer by that amount.  This will keep the values in the
        range of [0, 1].  Negative values should be left unmodified.
    */

    int mapHeight = terrain->get_map_height();
    int mapWidth = terrain->get_map_width();

    // Find maximum positive value
    float maxValue = 0.0f;

    for (int row = 0; row < mapHeight; ++row)
    {
        for (int col = 0; col < mapWidth; ++col)
        {
            float value = layer.get_value(row, col);
            if (value > maxValue)
            {
                maxValue = value;
            }
        }
    }

    // Normalize by dividing by max value (only positive values)
    if (maxValue > 0.0f)
    {
        for (int row = 0; row < mapHeight; ++row)
        {
            for (int col = 0; col < mapWidth; ++col)
            {
                float value = layer.get_value(row, col);
                if (value > 0.0f)
                {
                    layer.set_value(row, col, value / maxValue);
                }
                // Negative values are left unmodified
            }
        }
    }
}


void enemy_field_of_view(MapLayer<float>& layer, float fovAngle, float closeDistance, float occupancyValue, AStarAgent* enemy)
{
    /*
        First, clear out the old values in the map layer by setting any negative value to 0.
        Then, for every cell in the layer that is within the field of view cone, from the
        enemy agent, mark it with the occupancy value.  Take the dot product between the view
        vector and the vector from the agent to the cell, both normalized, and compare the
        cosines directly instead of taking the arccosine to avoid introducing floating-point
        inaccuracy (larger cosine means smaller angle).

        If the tile is close enough to the enemy (less than closeDistance),
        you only check if it's visible to enemy.  Make use of the is_clear_path
        helper function.  Otherwise, you must consider the direction the enemy is facing too.
        This creates a radius around the enemy that the player can be detected within, as well
        as a fov cone.
    */

    int mapHeight = terrain->get_map_height();
    int mapWidth = terrain->get_map_width();

    // Clear old negative values
    for (int row = 0; row < mapHeight; ++row)
    {
        for (int col = 0; col < mapWidth; ++col)
        {
            float value = layer.get_value(row, col);
            if (value < 0.0f)
            {
                layer.set_value(row, col, 0.0f);
            }
        }
    }

    const Vec3& enemyPos = enemy->get_position();
    Vec3 enemyForward = enemy->get_forward_vector();
    GridPos enemyGrid = terrain->get_grid_position(enemyPos);

    // Convert to 2D (XZ plane)
    Vec2 enemyForward2D(enemyForward.x, enemyForward.z);
    enemyForward2D.Normalize();

    // Convert FOV angle to cosine for comparison
    // Fix: Use correct conversion from degrees to radians and half-angle
    float fovCosine = std::cos((fovAngle * PI / 180.0f) * 0.5f); // Half angle in radians

    for (int row = 0; row < mapHeight; ++row)
    {
        for (int col = 0; col < mapWidth; ++col)
        {
            // Skip walls - they should not be marked
            if (terrain->is_wall(row, col))
            {
                continue;
            }

            Vec3 cellWorldPos = terrain->get_world_position(row, col);

            // Calculate distance to enemy in world units
            Vec3 toCell = cellWorldPos - enemyPos;
            float distance = toCell.Length();

            bool canSee = false;

            // Check line of sight first
            if (is_clear_path(enemyGrid.row, enemyGrid.col, row, col))
            {
                if (distance < closeDistance)
                {
                    // Within close distance - can always see if visible (detection radius)
                    canSee = true;
                }
                else
                {
                    // Check if within FOV cone
                    Vec2 toCell2D(toCell.x, toCell.z);
                    if (toCell2D.LengthSquared() > 0.01f) // Avoid division by zero
                    {
                        toCell2D.Normalize();
                        float dotProduct = enemyForward2D.Dot(toCell2D);

                        if (dotProduct >= fovCosine)
                        {
                            canSee = true;
                        }
                    }
                }
            }

            if (canSee)
            {
                layer.set_value(row, col, occupancyValue);
            }
        }
    }

    // Add 3x3 detection box behind the enemy for close-range detection
    // This allows the enemy to detect the player even when they sneak up from behind
    for (int dr = -1; dr <= 1; ++dr)
    {
        for (int dc = -1; dc <= 1; ++dc)
        {
            int checkRow = enemyGrid.row + dr;
            int checkCol = enemyGrid.col + dc;

            // Make sure the position is valid and not a wall
            if (terrain->is_valid_grid_position(checkRow, checkCol) &&
                !terrain->is_wall(checkRow, checkCol))
            {
                // Check if there's line of sight (no walls blocking)
                if (is_clear_path(enemyGrid.row, enemyGrid.col, checkRow, checkCol))
                {
                    // Mark this cell for detection regardless of FOV direction
                    layer.set_value(checkRow, checkCol, occupancyValue);
                }
            }
        }
    }
}

bool enemy_find_player(MapLayer<float>& layer, AStarAgent* enemy, Agent* player)
{
    /*
        Check if the player's current tile has a negative value, ie in the fov cone
        or within a detection radius.
    */

    const auto& playerWorldPos = player->get_position();
    const auto playerGridPos = terrain->get_grid_position(playerWorldPos);

    // verify a valid position was returned
    if (terrain->is_valid_grid_position(playerGridPos) == true)
    {
        if (layer.get_value(playerGridPos) < 0.0f)
        {
            return true;
        }
    }

    // player isn't in the detection radius or fov cone, OR somehow off the map
    return false;
}

bool enemy_seek_player(MapLayer<float>& layer, AStarAgent* enemy)
{
    /*
        Attempt to find a cell with the highest nonzero value (normalization may
        not produce exactly 1.0 due to floating point error), and then set it as
        the new target, using enemy->path_to.

        If there are multiple cells with the same highest value, then pick the
        cell closest to the enemy.

        Return whether a target cell was found.
    */

    int mapHeight = terrain->get_map_height();
    int mapWidth = terrain->get_map_width();

    float highestValue = 0.0f;
    GridPos bestTarget = { -1, -1 };
    float closestDistance = FLT_MAX;

    const Vec3& enemyPos = enemy->get_position();

    // Find the highest value cell
    for (int row = 0; row < mapHeight; ++row)
    {
        for (int col = 0; col < mapWidth; ++col)
        {
            float value = layer.get_value(row, col);

            if (value > 0.0f) // Only consider positive values
            {
                Vec3 cellWorldPos = terrain->get_world_position(row, col);
                float distance = (cellWorldPos - enemyPos).Length();

                if (value > highestValue ||
                    (std::abs(value - highestValue) < 0.001f && distance < closestDistance))
                {
                    highestValue = value;
                    bestTarget.row = row;
                    bestTarget.col = col;
                    closestDistance = distance;
                }
            }
        }
    }

    if (bestTarget.row != -1 && bestTarget.col != -1)
    {
        Vec3 targetWorldPos = terrain->get_world_position(bestTarget);
        enemy->path_to(targetWorldPos);
        return true;
    }

    return false;
}