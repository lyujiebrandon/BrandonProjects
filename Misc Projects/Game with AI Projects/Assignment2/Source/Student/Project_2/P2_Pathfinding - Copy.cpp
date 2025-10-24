#include <pch.h>
#include "Projects/ProjectTwo.h"
#include "P2_Pathfinding.h"
#include <algorithm>
#include <cmath>
#include <limits>

#pragma region Extra Credit 
bool ProjectTwo::implemented_floyd_warshall()
{
    return false; // Set to true if implementing Floyd-Warshall
}

bool ProjectTwo::implemented_goal_bounding()
{
    return false; // Set to true if implementing Goal Bounding
}
#pragma endregion

AStarPather::AStarPather() : currentSearchID(1)
{
}

AStarPather::~AStarPather()
{
}

bool AStarPather::initialize()
{
    // Pre-allocate grid for maximum map size
    grid.resize(Terrain::maxMapHeight);
    for (auto& row : grid)
    {
        row.resize(Terrain::maxMapWidth);
    }

    // Listen for map changes to update our internal representation
    Callback cb = std::bind(&AStarPather::onMapChange, this);
    Messenger::listen_for_message(Messages::MAP_CHANGE, cb);

    return true;
}

void AStarPather::shutdown()
{
    // Clear any dynamically allocated memory
    clearOpenList();
}

PathResult AStarPather::compute_path(PathRequest& request)
{
    // Validate start and goal positions
    GridPos start = terrain->get_grid_position(request.start);
    GridPos goal = terrain->get_grid_position(request.goal);

    // Check if positions are valid
    if (!terrain->is_valid_grid_position(start) || !terrain->is_valid_grid_position(goal))
    {
        return PathResult::IMPOSSIBLE;
    }

    // Check if start or goal is a wall
    if (terrain->is_wall(start) || terrain->is_wall(goal))
    {
        return PathResult::IMPOSSIBLE;
    }

    // If start equals goal, create trivial path
    if (start.row == goal.row && start.col == goal.col)
    {
        request.path.clear();
        request.path.push_back(request.start);
        return PathResult::COMPLETE;
    }

    // Perform A* search based on method
    if (request.settings.method == Method::ASTAR)
    {
        PathResult result = performAStarWithResult(request);

        if (result == PathResult::COMPLETE)
        {
            // Apply post-processing if requested
            if (request.settings.rubberBanding)
            {
                applyRubberBanding(request.path);
            }

            if (request.settings.smoothing)
            {
                applySmoothing(request.path);
            }

            // Ensure the path always ends at the exact goal position
            if (!request.path.empty() && request.path.back() != request.goal)
            {
                request.path.push_back(request.goal);
            }
        }

        return result;
    }

    // Other methods (Floyd-Warshall, etc.) would go here for extra credit
    return PathResult::IMPOSSIBLE;
}

PathResult AStarPather::performAStarWithResult(PathRequest& request)
{
    GridPos start = terrain->get_grid_position(request.start);
    GridPos goal = terrain->get_grid_position(request.goal);

    // Initialize search if this is a new request
    if (request.newRequest)
    {
        initializeSearch(start, goal, request);
        request.newRequest = false;
    }

    // Main A* loop
    while (!openList.empty())
    {
        // Get the cheapest node
        GridNode* current = openList.top();
        openList.pop();

        // Skip if this node has been superseded
        if (current->state != NodeState::OPEN || current->searchID != currentSearchID)
        {
            continue;
        }

        // Check if we reached the goal IMMEDIATELY when popping
        if (current->gridPos.row == goal.row && current->gridPos.col == goal.col)
        {
            // Keep goal colored blue, DON'T move to closed list
            if (request.settings.debugColoring)
            {
                terrain->set_color(current->gridPos, Colors::Blue);
            }

            reconstructPath(current, request);
            return PathResult::COMPLETE;
        }

        // Move current to closed list ONLY if it's not the goal
        current->state = NodeState::CLOSED;

        // Update visual debugging (color as yellow for closed list)
        if (request.settings.debugColoring)
        {
            terrain->set_color(current->gridPos, Colors::Yellow);
        }

        // Process all neighbors
        processNeighbors(current, goal, request);

        // Time-slicing: return PROCESSING if single step mode
        if (request.settings.singleStep)
        {
            return PathResult::PROCESSING; // Continue next frame
        }
    }

    // No path found
    return PathResult::IMPOSSIBLE;
}

bool AStarPather::performAStar(PathRequest& request)
{
    GridPos start = terrain->get_grid_position(request.start);
    GridPos goal = terrain->get_grid_position(request.goal);

    // Initialize search if this is a new request
    if (request.newRequest)
    {
        initializeSearch(start, goal, request);
        request.newRequest = false;
    }

    // Main A* loop
    while (!openList.empty())
    {
        // Get the cheapest node
        GridNode* current = openList.top();
        openList.pop();

        // Skip if this node has been superseded
        if (current->state != NodeState::OPEN || current->searchID != currentSearchID)
        {
            continue;
        }

        // Move current to closed list
        current->state = NodeState::CLOSED;

        // Update visual debugging
        if (request.settings.debugColoring)
        {
            terrain->set_color(current->gridPos, Colors::Yellow);
        }

        // Check if we reached the goal
        if (current->gridPos.row == goal.row && current->gridPos.col == goal.col)
        {
            reconstructPath(current, request);
            return true;
        }

        // Process all neighbors
        processNeighbors(current, goal, request);

        // Time-slicing: return PROCESSING if single step mode
        if (request.settings.singleStep)
        {
            return false; // Continue next frame
        }
    }

    // No path found
    return false;
}

void AStarPather::initializeSearch(const GridPos& start, const GridPos& goal, const PathRequest& request)
{
    // SAFE APPROACH: Simple increment searchID
    currentSearchID++;

    // Clear open list
    clearOpenList();

    // Initialize start node
    GridNode* startNode = &grid[start.row][start.col];
    startNode->parent = nullptr;
    startNode->givenCost = 0.0f;
    startNode->gridPos = start;
    startNode->searchID = currentSearchID;

    // Calculate proper f(x) = g(x) + h(x) * weight for start node
    float heuristic = calculateHeuristic(start, goal, request.settings.heuristic);
    startNode->finalCost = 0.0f + (heuristic * request.settings.weight);
    startNode->state = NodeState::OPEN;

    openList.push(startNode);

    // Visual debugging for start node
    if (request.settings.debugColoring)
    {
        terrain->set_color(start, Colors::Blue);
    }
}

void AStarPather::clearOpenList()
{
    // Clear the priority queue
    while (!openList.empty())
    {
        openList.pop();
    }
}

bool AStarPather::isValidAndWalkable(int row, int col) const
{
    return terrain->is_valid_grid_position(row, col) && !terrain->is_wall(row, col);
}

// SAFE VERSION: Precompute valid neighbors with bounds checking
void AStarPather::precomputeNeighbors()
{
    // Only precompute if terrain is available
    if (!terrain) return;

    int mapHeight = terrain->get_map_height();
    int mapWidth = terrain->get_map_width();

    // Bounds check for grid size
    if (mapHeight <= 0 || mapWidth <= 0 ||
        mapHeight > static_cast<int>(grid.size()) ||
        mapWidth > static_cast<int>(grid[0].size()))
    {
        return; // Skip precomputation if invalid dimensions
    }

    // For each node, calculate which neighbors are valid and store in bitmask
    for (int row = 0; row < mapHeight; ++row)
    {
        for (int col = 0; col < mapWidth; ++col)
        {
            GridNode& node = grid[row][col];
            node.validNeighbors = 0; // Reset bitmask

            // Check each of the 8 directions
            for (int i = 0; i < 8; ++i)
            {
                int newRow = row + NEIGHBOR_OFFSETS[i][0];
                int newCol = col + NEIGHBOR_OFFSETS[i][1];

                // If this neighbor is valid and walkable, set the bit
                if (isValidAndWalkable(newRow, newCol))
                {
                    // For diagonal moves (indices 4-7), also check corner cutting
                    if (i >= 4) // Diagonal directions
                    {
                        int adjRow1 = row + NEIGHBOR_OFFSETS[i][0];
                        int adjCol1 = col;
                        int adjRow2 = row;
                        int adjCol2 = col + NEIGHBOR_OFFSETS[i][1];

                        // Only allow diagonal if both adjacent cells are walkable
                        if (isValidAndWalkable(adjRow1, adjCol1) &&
                            isValidAndWalkable(adjRow2, adjCol2))
                        {
                            node.validNeighbors |= (1 << i); // Set bit i
                        }
                    }
                    else
                    {
                        node.validNeighbors |= (1 << i); // Set bit i for cardinals
                    }
                }
            }
        }
    }
}

// HYBRID APPROACH: Use precomputed data when available, fallback to original logic
void AStarPather::processNeighbors(GridNode* current, const GridPos& goal, const PathRequest& request)
{
    // Use precomputed neighbor bitmask if available, otherwise fallback to original
    bool usePrecomputed = (current->validNeighbors != 0 || terrain->is_wall(current->gridPos));

    if (usePrecomputed && current->validNeighbors != 0)
    {
        // OPTIMIZED PATH: Use precomputed bitmask
        unsigned char validMask = current->validNeighbors;

        for (int i = 0; i < 8; ++i)
        {
            // Skip if this neighbor is not valid (bit not set)
            if (!(validMask & (1 << i))) continue;

            int newRow = current->gridPos.row + NEIGHBOR_OFFSETS[i][0];
            int newCol = current->gridPos.col + NEIGHBOR_OFFSETS[i][1];

            GridNode* neighbor = &grid[newRow][newCol];
            GridPos neighborPos = { newRow, newCol };

            float movementCost = MOVEMENT_COSTS[i];
            float newGivenCost = current->givenCost + movementCost;

            if (neighbor->searchID == currentSearchID)
            {
                if (neighbor->state == NodeState::CLOSED && newGivenCost >= neighbor->givenCost)
                    continue;
                if (neighbor->state == NodeState::OPEN && newGivenCost >= neighbor->givenCost)
                    continue;
            }

            addToOpenList(neighbor, current, newGivenCost, neighborPos, goal, request);
        }
    }
    else
    {
        // FALLBACK PATH: Use original safe logic
        for (int i = 0; i < 8; ++i)
        {
            int newRow = current->gridPos.row + NEIGHBOR_OFFSETS[i][0];
            int newCol = current->gridPos.col + NEIGHBOR_OFFSETS[i][1];

            // Skip invalid or unwalkable positions
            if (!isValidAndWalkable(newRow, newCol))
            {
                continue;
            }

            // Diagonal movement validation for indices 4-7
            if (i >= 4) // Diagonal directions
            {
                int adjRow1 = current->gridPos.row + NEIGHBOR_OFFSETS[i][0];
                int adjCol1 = current->gridPos.col;
                int adjRow2 = current->gridPos.row;
                int adjCol2 = current->gridPos.col + NEIGHBOR_OFFSETS[i][1];

                if (!isValidAndWalkable(adjRow1, adjCol1) || !isValidAndWalkable(adjRow2, adjCol2))
                {
                    continue; // Cannot move diagonally
                }
            }

            GridNode* neighbor = &grid[newRow][newCol];
            GridPos neighborPos = { newRow, newCol };

            float movementCost = MOVEMENT_COSTS[i];
            float newGivenCost = current->givenCost + movementCost;

            if (neighbor->searchID == currentSearchID)
            {
                if (neighbor->state == NodeState::CLOSED && newGivenCost >= neighbor->givenCost)
                    continue;
                if (neighbor->state == NodeState::OPEN && newGivenCost >= neighbor->givenCost)
                    continue;
            }

            addToOpenList(neighbor, current, newGivenCost, neighborPos, goal, request);
        }
    }
}

void AStarPather::addToOpenList(GridNode* node, GridNode* parent, float newGivenCost,
    const GridPos& nodePos, const GridPos& goal, const PathRequest& request)
{
    // Update node information
    node->parent = parent;
    node->givenCost = newGivenCost;
    node->gridPos = nodePos;
    node->searchID = currentSearchID;

    // Calculate heuristic and final cost
    float heuristic = calculateHeuristic(node->gridPos, goal, request.settings.heuristic);
    node->finalCost = newGivenCost + (heuristic * request.settings.weight);

    // Set state and add to open list
    node->state = NodeState::OPEN;
    openList.push(node);

    // Update visual debugging
    if (request.settings.debugColoring)
    {
        terrain->set_color(node->gridPos, Colors::Blue);
    }
}

void AStarPather::reconstructPath(GridNode* goalNode, PathRequest& request)
{
    request.path.clear();

    // Build path backwards from goal to start
    std::vector<GridNode*> reversePath;
    GridNode* current = goalNode;

    while (current != nullptr)
    {
        reversePath.push_back(current);
        current = current->parent;
    }

    // Convert to world positions and reverse
    for (auto it = reversePath.rbegin(); it != reversePath.rend(); ++it)
    {
        Vec3 worldPos = terrain->get_world_position((*it)->gridPos);
        request.path.push_back(worldPos);
    }

    // Ensure the path ends at the exact requested goal position
    if (!request.path.empty())
    {
        request.path.back() = request.goal;
    }
}

// OPTIMIZED: Special case for Octile (speed test heuristic) 
float AStarPather::calculateHeuristic(const GridPos& from, const GridPos& to, Heuristic type) const
{
    // Speed optimization for most common case
    if (type == Heuristic::OCTILE)
    {
        int dx = std::abs(from.row - to.row);
        int dy = std::abs(from.col - to.col);
        int minDiff = std::min(dx, dy);
        int maxDiff = std::max(dx, dy);
        return static_cast<float>(minDiff) * SQRT2 + static_cast<float>(maxDiff - minDiff);
    }

    // Fallback for other heuristics
    switch (type)
    {
    case Heuristic::CHEBYSHEV:
        return chebyshevDistance(from, to);
    case Heuristic::MANHATTAN:
        return manhattanDistance(from, to);
    case Heuristic::EUCLIDEAN:
        return euclideanDistance(from, to);
    case Heuristic::INCONSISTENT:
        return inconsistentHeuristic(from, to);
    default:
        return octileDistance(from, to);
    }
}

float AStarPather::octileDistance(const GridPos& from, const GridPos& to) const
{
    int dx = std::abs(from.row - to.row);
    int dy = std::abs(from.col - to.col);
    int minDiff = std::min(dx, dy);
    int maxDiff = std::max(dx, dy);
    return static_cast<float>(minDiff) * SQRT2 + static_cast<float>(maxDiff - minDiff);
}

float AStarPather::chebyshevDistance(const GridPos& from, const GridPos& to) const
{
    int xDiff = std::abs(from.row - to.row);
    int yDiff = std::abs(from.col - to.col);
    return static_cast<float>(std::max(xDiff, yDiff));
}

float AStarPather::manhattanDistance(const GridPos& from, const GridPos& to) const
{
    int xDiff = std::abs(from.row - to.row);
    int yDiff = std::abs(from.col - to.col);
    return static_cast<float>(xDiff + yDiff);
}

float AStarPather::euclideanDistance(const GridPos& from, const GridPos& to) const
{
    float xDiff = static_cast<float>(from.row - to.row);
    float yDiff = static_cast<float>(from.col - to.col);
    return std::sqrt(xDiff * xDiff + yDiff * yDiff);
}

float AStarPather::inconsistentHeuristic(const GridPos& from, const GridPos& to) const
{
    if ((from.row + from.col) % 2 > 0)
    {
        return euclideanDistance(from, to);
    }
    return 0.0f;
}

void AStarPather::applyRubberBanding(WaypointList& path)
{
    if (path.size() <= 2)
    {
        return; // Can't rubberband with 2 or fewer points
    }

    std::vector<Vec3> pathVec(path.begin(), path.end());
    WaypointList rubberbandedPath;

    // Store the exact goal position to ensure we end there
    Vec3 exactGoal = pathVec.back();

    // Always start with the first point
    rubberbandedPath.push_back(pathVec[0]);

    size_t currentIndex = 0;

    while (currentIndex < pathVec.size() - 1)
    {
        size_t furthestVisible = currentIndex;

        // Find the furthest point we can see
        for (size_t testIndex = currentIndex + 1; testIndex < pathVec.size(); ++testIndex)
        {
            if (canSeeTarget(pathVec[currentIndex], pathVec[testIndex]))
            {
                furthestVisible = testIndex;
            }
            else
            {
                // Can't see this point, so stop checking further points
                break;
            }
        }

        // Move to the furthest visible point
        if (furthestVisible > currentIndex)
        {
            currentIndex = furthestVisible;

            // Add this point to the path (unless it's the last point)
            if (currentIndex < pathVec.size() - 1)
            {
                rubberbandedPath.push_back(pathVec[currentIndex]);
            }
        }
        else
        {
            // If we can't see any further points, move to the next point
            currentIndex++;
            if (currentIndex < pathVec.size() - 1)
            {
                rubberbandedPath.push_back(pathVec[currentIndex]);
            }
        }
    }

    // Always end with the exact goal position
    rubberbandedPath.push_back(exactGoal);

    path = std::move(rubberbandedPath);
}

void AStarPather::optimizeMovementPattern(WaypointList& path)
{
    if (path.size() <= 2)
    {
        return;
    }

    std::vector<Vec3> pathVec(path.begin(), path.end());
    WaypointList optimizedPath;

    optimizedPath.push_back(pathVec[0]); // Start point

    for (size_t i = 0; i < pathVec.size() - 1; ++i)
    {
        Vec3 current = pathVec[i];

        // Look for next waypoint that we can see
        for (size_t j = i + 1; j < pathVec.size(); ++j)
        {
            if (canSeeTarget(current, pathVec[j]))
            {
                // Check if this creates the desired movement pattern
                Vec3 direction = pathVec[j] - current;

                // If it's a significant diagonal movement, prefer it
                if (std::abs(direction.x) > 0.1f && std::abs(direction.z) > 0.1f)
                {
                    // Add intermediate waypoints for better movement pattern
                    if (j - i > 2)
                    {
                        // Add a waypoint that creates diagonal then vertical movement
                        size_t midPoint = i + (j - i) / 2;
                        if (midPoint < pathVec.size() && canSeeTarget(current, pathVec[midPoint]))
                        {
                            optimizedPath.push_back(pathVec[midPoint]);
                        }
                    }

                    if (j < pathVec.size() - 1) // Don't add goal twice
                    {
                        optimizedPath.push_back(pathVec[j]);
                    }
                    i = j - 1; // Move forward in the loop
                    break;
                }
                else if (j == pathVec.size() - 1)
                {
                    // This is the goal, add it
                    optimizedPath.push_back(pathVec[j]);
                    i = j - 1;
                    break;
                }
            }
            else
            {
                // Can't see this point, add the previous visible one
                if (j > i + 1)
                {
                    optimizedPath.push_back(pathVec[j - 1]);
                    i = j - 2;
                }
                else
                {
                    optimizedPath.push_back(pathVec[i + 1]);
                    i = i;
                }
                break;
            }
        }
    }

    // Ensure we end with the goal
    if (optimizedPath.empty() || optimizedPath.back() != pathVec.back())
    {
        optimizedPath.push_back(pathVec.back());
    }

    path = std::move(optimizedPath);
}

void AStarPather::optimizePathMovement(WaypointList& path)
{
    if (path.size() <= 2)
    {
        return;
    }

    std::vector<Vec3> pathVec(path.begin(), path.end());
    WaypointList optimizedPath;

    optimizedPath.push_back(pathVec[0]); // Start point

    for (size_t i = 0; i < pathVec.size() - 1; ++i)
    {
        Vec3 current = pathVec[i];
        Vec3 goal = pathVec.back(); // Final destination

        // Calculate direction to goal
        Vec3 toGoal = goal - current;
        float deltaX = toGoal.x;
        float deltaZ = toGoal.z;

        // If we can see the goal directly, go there
        if (canSeeTarget(current, goal))
        {
            // Check if we should add an intermediate point for better movement
            if (std::abs(deltaX) > 1e-6f && std::abs(deltaZ) > 1e-6f)
            {
                // Both X and Z movement needed - prefer diagonal first
                float diagDistance = std::min(std::abs(deltaX), std::abs(deltaZ));

                // Create diagonal waypoint
                Vec3 diagonalPoint = current;
                diagonalPoint.x += (deltaX > 0 ? diagDistance : -diagDistance);
                diagonalPoint.z += (deltaZ > 0 ? diagDistance : -diagDistance);

                // Only add diagonal point if it's safe and different from current
                if (canSeeTarget(current, diagonalPoint) &&
                    canSeeTarget(diagonalPoint, goal) &&
                    (diagonalPoint.x != current.x || diagonalPoint.z != current.z))
                {
                    optimizedPath.push_back(diagonalPoint);
                }
            }

            optimizedPath.push_back(goal);
            break;
        }
        else
        {
            // Can't see goal, add next waypoint from original path
            if (i + 1 < pathVec.size())
            {
                optimizedPath.push_back(pathVec[i + 1]);
            }
        }
    }

    path = std::move(optimizedPath);
}

bool AStarPather::canSeeTarget(const Vec3& from, const Vec3& to) const
{
    GridPos fromGrid = terrain->get_grid_position(from);
    GridPos toGrid = terrain->get_grid_position(to);

    // If start and end are the same, we can "see" it
    if (fromGrid.row == toGrid.row && fromGrid.col == toGrid.col)
    {
        return true;
    }

    // Use bounding box method for line-of-sight
    return lineSegmentClearOfWallsBoundingBox(from, to);
}

bool AStarPather::lineSegmentClearOfWallsBoundingBox(const Vec3& start, const Vec3& end) const
{
    GridPos startGrid = terrain->get_grid_position(start);
    GridPos endGrid = terrain->get_grid_position(end);

    // Calculate bounding box of the line segment
    int minRow = std::min(startGrid.row, endGrid.row);
    int maxRow = std::max(startGrid.row, endGrid.row);
    int minCol = std::min(startGrid.col, endGrid.col);
    int maxCol = std::max(startGrid.col, endGrid.col);

    // Expand bounding box slightly to ensure we don't miss edge cases
    minRow = std::max(0, minRow);
    minCol = std::max(0, minCol);
    maxRow = std::min(terrain->get_map_height() - 1, maxRow);
    maxCol = std::min(terrain->get_map_width() - 1, maxCol);

    // Check each cell in the bounding box
    for (int row = minRow; row <= maxRow; ++row)
    {
        for (int col = minCol; col <= maxCol; ++col)
        {
            // Skip if this cell is not a wall
            if (!terrain->is_wall(row, col))
            {
                continue;
            }

            // Check if the line segment passes through this wall cell
            if (linePassesThroughCell(start, end, row, col))
            {
                return false; // Line is blocked by this wall
            }
        }
    }

    return true; // Line is clear of all walls
}

bool AStarPather::linePassesThroughCell(const Vec3& lineStart, const Vec3& lineEnd, int gridRow, int gridCol) const
{
    // Get the world position bounds of this grid cell
    Vec3 cellCenter = terrain->get_world_position(gridRow, gridCol);
    float cellSize = Terrain::mapSizeInWorld / std::max(terrain->get_map_height(), terrain->get_map_width());
    float halfCell = cellSize * 0.5f;

    // Add a smaller buffer around walls to match expected behavior
    float buffer = cellSize * 0.05f; // Reduced from 10% to 5% buffer
    float expandedHalfCell = halfCell + buffer;

    // Expanded cell bounds (walls are effectively larger)
    float cellMinX = cellCenter.x - expandedHalfCell;
    float cellMaxX = cellCenter.x + expandedHalfCell;
    float cellMinZ = cellCenter.z - expandedHalfCell;
    float cellMaxZ = cellCenter.z + expandedHalfCell;

    // Line segment endpoints
    float x1 = lineStart.x;
    float z1 = lineStart.z;
    float x2 = lineEnd.x;
    float z2 = lineEnd.z;

    // If either endpoint is inside the expanded cell, line passes through
    if ((x1 >= cellMinX && x1 <= cellMaxX && z1 >= cellMinZ && z1 <= cellMaxZ) ||
        (x2 >= cellMinX && x2 <= cellMaxX && z2 >= cellMinZ && z2 <= cellMaxZ))
    {
        return true;
    }

    // Check line-rectangle intersection using parametric line equation
    float dx = x2 - x1;
    float dz = z2 - z1;

    // Handle degenerate cases
    if (std::abs(dx) < 1e-6f && std::abs(dz) < 1e-6f)
    {
        return false; // Point line, already checked above
    }

    // Calculate intersection parameters for each edge of the expanded rectangle
    float tMin = 0.0f;
    float tMax = 1.0f;

    // Check X bounds
    if (std::abs(dx) > 1e-6f)
    {
        float t1 = (cellMinX - x1) / dx;
        float t2 = (cellMaxX - x1) / dx;
        if (t1 > t2) std::swap(t1, t2);
        tMin = std::max(tMin, t1);
        tMax = std::min(tMax, t2);
    }
    else
    {
        // Line is vertical in Z, check if it's within expanded Z bounds
        if (z1 < cellMinZ || z1 > cellMaxZ)
        {
            return false;
        }
    }

    // Line intersects the expanded rectangle if tMin <= tMax
    return tMin <= tMax;
}

bool AStarPather::lineSegmentClearOfWalls(const Vec3& start, const Vec3& end) const
{
    // Convert world positions to grid coordinates for bounds checking
    GridPos startGrid = terrain->get_grid_position(start);
    GridPos endGrid = terrain->get_grid_position(end);

    // Calculate the bounding box of the line segment in grid space
    int minRow = std::min(startGrid.row, endGrid.row);
    int maxRow = std::max(startGrid.row, endGrid.row);
    int minCol = std::min(startGrid.col, endGrid.col);
    int maxCol = std::max(startGrid.col, endGrid.col);

    // Add padding to ensure we check all potentially intersected cells
    minRow = std::max(0, minRow - 1);
    minCol = std::max(0, minCol - 1);
    maxRow = std::min(terrain->get_map_height() - 1, maxRow + 1);
    maxCol = std::min(terrain->get_map_width() - 1, maxCol + 1);

    // Check all grid cells in the bounding box
    for (int row = minRow; row <= maxRow; ++row)
    {
        for (int col = minCol; col <= maxCol; ++col)
        {
            // Skip if this cell is not a wall
            if (!terrain->is_wall(row, col))
            {
                continue;
            }

            // Check if the line segment intersects this wall cell's AABB
            if (lineIntersectsAABB(start, end, row, col))
            {
                return false; // Line is blocked by a wall
            }
        }
    }

    return true; // Line is clear of all walls
}

bool AStarPather::lineIntersectsAABB(const Vec3& lineStart, const Vec3& lineEnd, int gridRow, int gridCol) const
{
    // Get the world position bounds of this grid cell
    Vec3 cellCenter = terrain->get_world_position(gridRow, gridCol);
    float cellSize = Terrain::mapSizeInWorld / std::max(terrain->get_map_height(), terrain->get_map_width());
    float halfCell = cellSize * 0.5f;

    // AABB bounds for this grid cell
    float aabbMinX = cellCenter.x - halfCell;
    float aabbMaxX = cellCenter.x + halfCell;
    float aabbMinZ = cellCenter.z - halfCell;
    float aabbMaxZ = cellCenter.z + halfCell;

    // Line segment points
    float x1 = lineStart.x;
    float z1 = lineStart.z;
    float x2 = lineEnd.x;
    float z2 = lineEnd.z;

    // Line direction vector
    float dx = x2 - x1;
    float dz = z2 - z1;

    // If line is a point, check if it's inside the AABB
    if (std::abs(dx) < 1e-6f && std::abs(dz) < 1e-6f)
    {
        return (x1 >= aabbMinX && x1 <= aabbMaxX && z1 >= aabbMinZ && z1 <= aabbMaxZ);
    }

    // Calculate t values for intersection with AABB planes
    float tMinX, tMaxX, tMinZ, tMaxZ;

    if (std::abs(dx) < 1e-6f) // Line is vertical in X
    {
        if (x1 < aabbMinX || x1 > aabbMaxX)
            return false;
        tMinX = -std::numeric_limits<float>::infinity();
        tMaxX = std::numeric_limits<float>::infinity();
    }
    else
    {
        float invDx = 1.0f / dx;
        tMinX = (aabbMinX - x1) * invDx;
        tMaxX = (aabbMaxX - x1) * invDx;
        if (tMinX > tMaxX) std::swap(tMinX, tMaxX);
    }

    if (std::abs(dz) < 1e-6f) // Line is vertical in Z
    {
        if (z1 < aabbMinZ || z1 > aabbMaxZ)
            return false;
        tMinZ = -std::numeric_limits<float>::infinity();
        tMaxZ = std::numeric_limits<float>::infinity();
    }
    else
    {
        float invDz = 1.0f / dz;
        tMinZ = (aabbMinZ - z1) * invDz;
        tMaxZ = (aabbMaxZ - z1) * invDz;
        if (tMinZ > tMaxZ) std::swap(tMinZ, tMaxZ);
    }

    // Calculate intersection interval
    float tMin = std::max(tMinX, tMinZ);
    float tMax = std::min(tMaxX, tMaxZ);

    // Check if intersection occurs within the line segment [0, 1]
    if (tMax < 0.0f || tMin > 1.0f || tMin > tMax)
    {
        return false; // No intersection within line segment
    }

    return true; // Line segment intersects the AABB
}

void AStarPather::applySmoothing(WaypointList& path)
{
    if (path.size() < 2)
    {
        return;
    }

    // First ensure minimum spacing for spline generation
    ensureMinimumSpacing(path);

    // Then add spline points
    addSplinePoints(path);
}

void AStarPather::ensureMinimumSpacing(WaypointList& path)
{
    WaypointList newPath;

    for (auto it = path.begin(); it != path.end(); ++it)
    {
        newPath.push_back(*it);

        auto next = std::next(it);
        if (next != path.end())
        {
            Vec3 diff = *next - *it;
            float distance = diff.Length();

            if (distance > GRID_UNIT_DISTANCE)
            {
                // Add intermediate points
                int numPoints = static_cast<int>(distance / GRID_UNIT_DISTANCE);
                for (int i = 1; i < numPoints; ++i)
                {
                    float t = static_cast<float>(i) / numPoints;
                    Vec3 interpolated = *it + diff * t;
                    newPath.push_back(interpolated);
                }
            }
        }
    }

    path = std::move(newPath);
}

void AStarPather::addSplinePoints(WaypointList& path)
{
    if (path.size() < 4)
    {
        return; // Need at least 4 points for Catmull-Rom spline
    }

    WaypointList splinePath;
    std::vector<Vec3> pathVec(path.begin(), path.end());

    for (size_t i = 0; i < pathVec.size() - 1; ++i)
    {
        splinePath.push_back(pathVec[i]);

        // Get 4 control points for spline
        Vec3 p0 = (i == 0) ? pathVec[i] : pathVec[i - 1];
        Vec3 p1 = pathVec[i];
        Vec3 p2 = pathVec[i + 1];
        Vec3 p3 = (i + 2 >= pathVec.size()) ? pathVec[i + 1] : pathVec[i + 2];

        // Add 3 spline points between each pair of waypoints
        for (int j = 1; j <= 3; ++j)
        {
            float t = j / 4.0f;
            Vec3 splinePoint = Vec3::CatmullRom(p0, p1, p2, p3, t);
            splinePath.push_back(splinePoint);
        }
    }

    // Add the final point
    splinePath.push_back(pathVec.back());

    path = std::move(splinePath);
}

void AStarPather::updateVisualDebugging(const PathRequest& request)
{
    if (!request.settings.debugColoring)
    {
        return;
    }

    // Visual debugging is handled in the main pathfinding loop
    // Open list nodes are colored blue, closed list nodes are colored yellow
}

void AStarPather::onMapChange()
{
    // Clear any cached data when map changes
    currentSearchID++;
    clearOpenList();

    // SAFE: Try to precompute neighbors, but don't crash if it fails
    try
    {
        precomputeNeighbors();
    }
    catch (...)
    {
        // If precomputation fails, the fallback path will still work
    }
}

void AStarPather::debugRubberBanding(const WaypointList& originalPath, const WaypointList& rubberbandedPath) const
{
    // This function can be used to visualize the rubber banding process
    // Color the original path in one color and the rubberbanded path in another

    // Mark original path points in orange
    for (const auto& point : originalPath)
    {
        GridPos gridPos = terrain->get_grid_position(point);
        if (terrain->is_valid_grid_position(gridPos))
        {
            terrain->set_color(gridPos, Colors::Orange);
        }
    }

    // Mark rubberbanded path points in red (will override orange for kept points)
    for (const auto& point : rubberbandedPath)
    {
        GridPos gridPos = terrain->get_grid_position(point);
        if (terrain->is_valid_grid_position(gridPos))
        {
            terrain->set_color(gridPos, Colors::Red);
        }
    }
}