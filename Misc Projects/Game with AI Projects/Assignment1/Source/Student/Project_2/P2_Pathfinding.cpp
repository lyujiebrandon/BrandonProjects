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

// Static member initialization
HeuristicLookup AStarPather::heuristicLookup;

// HeuristicLookup implementation
HeuristicLookup::HeuristicLookup()
{
    // Precompute octile distances for performance
    for (int dx = 0; dx < MAX_DISTANCE; ++dx)
    {
        for (int dy = 0; dy < MAX_DISTANCE; ++dy)
        {
            int minDiff = std::min(dx, dy);
            int maxDiff = std::max(dx, dy);
            octileLookup[dx][dy] = static_cast<float>(minDiff) * 1.41421356f + static_cast<float>(maxDiff - minDiff);
        }
    }
}

float HeuristicLookup::getOctileDistance(int dx, int dy) const
{
    if (dx < MAX_DISTANCE && dy < MAX_DISTANCE)
        return octileLookup[dx][dy];

    // Fallback for large distances
    int minDiff = std::min(dx, dy);
    int maxDiff = std::max(dx, dy);
    return static_cast<float>(minDiff) * 1.41421356f + static_cast<float>(maxDiff - minDiff);
}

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
            // Apply post-processing if requested - USE FIXED VERSIONS
            if (request.settings.rubberBanding)
            {
                applyRubberBanding(request.path); // Now uses the fixed version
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

    // Track the best goal node found so far (for inconsistent heuristics)
    GridNode* bestGoalNode = nullptr;
    float bestGoalCost = std::numeric_limits<float>::infinity();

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

        // Check if this is the goal
        bool isGoal = (current->gridPos.row == goal.row && current->gridPos.col == goal.col);

        if (isGoal)
        {
            // For inconsistent heuristics, we might find the goal multiple times
            // Keep track of the best one
            if (current->givenCost < bestGoalCost)
            {
                bestGoalNode = current;
                bestGoalCost = current->givenCost;
            }

            // For consistent heuristics (most cases), we can stop immediately
            // For inconsistent heuristics, we need to check if there might be better paths
            if (request.settings.heuristic != Heuristic::INCONSISTENT)
            {
                // Safe to stop immediately for consistent heuristics
                if (request.settings.debugColoring)
                {
                    terrain->set_color(current->gridPos, Colors::Blue);
                }
                reconstructPath(current, request);
                return PathResult::COMPLETE;
            }
            else
            {
                // For inconsistent heuristics, continue searching but don't close the goal
                // This allows us to find better paths to the goal later
                if (request.settings.debugColoring)
                {
                    terrain->set_color(current->gridPos, Colors::Blue);
                }

                // Don't move goal to closed list - continue processing neighbors
                // but check if all remaining open nodes have higher f-cost than our best goal
                if (!openList.empty())
                {
                    GridNode* nextBest = openList.top();
                    if (nextBest->finalCost >= bestGoalNode->finalCost)
                    {
                        // No better path possible, use the best goal we found
                        reconstructPath(bestGoalNode, request);
                        return PathResult::COMPLETE;
                    }
                }
                // Continue searching...
            }
        }

        // Move current to closed list (only if not goal in inconsistent heuristic case)
        if (!isGoal || request.settings.heuristic != Heuristic::INCONSISTENT)
        {
            current->state = NodeState::CLOSED;
        }

        // Update visual debugging (color as yellow for closed list)
        if (request.settings.debugColoring && (!isGoal || request.settings.heuristic != Heuristic::INCONSISTENT))
        {
            terrain->set_color(current->gridPos, Colors::Yellow);
        }

        // Process all neighbors using optimized version
        processNeighbors(current, goal, request);

        // Time-slicing: return PROCESSING if single step mode
        if (request.settings.singleStep)
        {
            return PathResult::PROCESSING; // Continue next frame
        }
    }

    // If we get here and have a best goal (inconsistent heuristic case), use it
    if (bestGoalNode != nullptr)
    {
        reconstructPath(bestGoalNode, request);
        return PathResult::COMPLETE;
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

        // Process all neighbors using optimized version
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

// OPTIMIZED VERSION: Single linear pass instead of nested loops
void AStarPather::precomputeNeighbors()
{
    if (!terrain) return;

    int mapHeight = terrain->get_map_height();
    int mapWidth = terrain->get_map_width();

    if (mapHeight <= 0 || mapWidth <= 0 ||
        mapHeight > static_cast<int>(grid.size()) ||
        mapWidth > static_cast<int>(grid[0].size()))
    {
        return;
    }

    // OPTIMIZATION: Single linear pass instead of nested loops
    int totalCells = mapHeight * mapWidth;
    for (int linearIndex = 0; linearIndex < totalCells; ++linearIndex)
    {
        // Convert linear index back to row/col
        int row = linearIndex / mapWidth;
        int col = linearIndex % mapWidth;

        GridNode& node = grid[row][col];
        node.validNeighbors = 0;

        // Use bit manipulation for faster neighbor checking
        for (int i = 0; i < 8; ++i)
        {
            int newRow = row + NEIGHBOR_OFFSETS[i][0];
            int newCol = col + NEIGHBOR_OFFSETS[i][1];

            if (isValidAndWalkable(newRow, newCol))
            {
                if (i >= 4) // Diagonal check
                {
                    int adjRow1 = row + NEIGHBOR_OFFSETS[i][0];
                    int adjCol1 = col;
                    int adjRow2 = row;
                    int adjCol2 = col + NEIGHBOR_OFFSETS[i][1];

                    if (isValidAndWalkable(adjRow1, adjCol1) &&
                        isValidAndWalkable(adjRow2, adjCol2))
                    {
                        node.validNeighbors |= (1 << i);
                    }
                }
                else
                {
                    node.validNeighbors |= (1 << i);
                }
            }
        }
    }
}

// Main processNeighbors function that delegates to optimized version
void AStarPather::processNeighbors(GridNode* current, const GridPos& goal, const PathRequest& request)
{
    processNeighborsOptimized(current, goal, request);
}

// OPTIMIZED VERSION: Use bit manipulation and early termination
void AStarPather::processNeighborsOptimized(GridNode* current, const GridPos& goal, const PathRequest& request)
{
    // Use precomputed bitmask for maximum efficiency
    unsigned char validMask = current->validNeighbors;

    // Early exit if no valid neighbors
    if (validMask == 0)
    {
        // Fallback to runtime checking only if needed
        processNeighborsFallback(current, goal, request);
        return;
    }

    // OPTIMIZATION: Use bit scanning instead of loop iteration
    while (validMask != 0)
    {
        // Find the next set bit (next valid neighbor)
        // For MSVC, use _BitScanForward; for GCC/Clang, use __builtin_ctz
#ifdef _MSC_VER
        unsigned long i;
        _BitScanForward(&i, validMask);
#else
        int i = __builtin_ctz(validMask); // Count trailing zeros (GCC/Clang builtin)
#endif

        validMask &= (validMask - 1);     // Clear the lowest set bit

        int newRow = current->gridPos.row + NEIGHBOR_OFFSETS[i][0];
        int newCol = current->gridPos.col + NEIGHBOR_OFFSETS[i][1];

        GridNode* neighbor = &grid[newRow][newCol];
        GridPos neighborPos = { newRow, newCol };

        float movementCost = MOVEMENT_COSTS[i];
        float newGivenCost = current->givenCost + movementCost;

        // Early exit if this path is worse
        if (neighbor->searchID == currentSearchID && newGivenCost >= neighbor->givenCost)
        {
            continue;
        }

        // Handle state transitions for inconsistent heuristics
        if (neighbor->searchID == currentSearchID)
        {
            if ((neighbor->state == NodeState::CLOSED || neighbor->state == NodeState::OPEN) &&
                newGivenCost < neighbor->givenCost)
            {
                addToOpenList(neighbor, current, newGivenCost, neighborPos, goal, request);
            }
        }
        else
        {
            addToOpenList(neighbor, current, newGivenCost, neighborPos, goal, request);
        }
    }
}

// Fallback function for when precomputed neighbors aren't available
void AStarPather::processNeighborsFallback(GridNode* current, const GridPos& goal, const PathRequest& request)
{
    // Use unrolled loop for the 8 directions - compiler can optimize this better
    static constexpr int DIRECTION_COUNT = 8;

    for (int i = 0; i < DIRECTION_COUNT; ++i)
    {
        int newRow = current->gridPos.row + NEIGHBOR_OFFSETS[i][0];
        int newCol = current->gridPos.col + NEIGHBOR_OFFSETS[i][1];

        if (!isValidAndWalkable(newRow, newCol))
            continue;

        // Diagonal validation (only for directions 4-7)
        if (i >= 4)
        {
            int adjRow1 = current->gridPos.row + NEIGHBOR_OFFSETS[i][0];
            int adjCol1 = current->gridPos.col;
            int adjRow2 = current->gridPos.row;
            int adjCol2 = current->gridPos.col + NEIGHBOR_OFFSETS[i][1];

            if (!isValidAndWalkable(adjRow1, adjCol1) || !isValidAndWalkable(adjRow2, adjCol2))
                continue;
        }

        GridNode* neighbor = &grid[newRow][newCol];
        GridPos neighborPos = { newRow, newCol };
        float movementCost = MOVEMENT_COSTS[i];
        float newGivenCost = current->givenCost + movementCost;

        if (neighbor->searchID == currentSearchID && newGivenCost >= neighbor->givenCost)
            continue;

        if (neighbor->searchID == currentSearchID)
        {
            if ((neighbor->state == NodeState::CLOSED || neighbor->state == NodeState::OPEN) &&
                newGivenCost < neighbor->givenCost)
            {
                addToOpenList(neighbor, current, newGivenCost, neighborPos, goal, request);
            }
        }
        else
        {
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

    // Calculate heuristic and final cost using optimized version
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

// Main heuristic function delegates to optimized version
float AStarPather::calculateHeuristic(const GridPos& from, const GridPos& to, Heuristic type) const
{
    return calculateHeuristicOptimized(from, to, type);
}

// OPTIMIZED: Use lookup table and branch prediction optimization
float AStarPather::calculateHeuristicOptimized(const GridPos& from, const GridPos& to, Heuristic type) const
{
    int dx = std::abs(from.row - to.row);
    int dy = std::abs(from.col - to.col);

    // Speed optimization for most common case - put Octile first
    if (type == Heuristic::OCTILE)
    {
        return heuristicLookup.getOctileDistance(dx, dy);
    }

    // Fallback for other heuristics
    switch (type)
    {
    case Heuristic::MANHATTAN:
        return static_cast<float>(dx + dy);
    case Heuristic::CHEBYSHEV:
        return static_cast<float>(std::max(dx, dy));
    case Heuristic::EUCLIDEAN:
        return std::sqrt(static_cast<float>(dx * dx + dy * dy));
    case Heuristic::INCONSISTENT:
        return ((from.row + from.col) % 2 == 0) ?
            std::sqrt(static_cast<float>(dx * dx + dy * dy)) : 0.0f;
    default:
        return heuristicLookup.getOctileDistance(dx, dy);
    }
}

float AStarPather::octileDistance(const GridPos& from, const GridPos& to) const
{
    int dx = std::abs(from.row - to.row);
    int dy = std::abs(from.col - to.col);
    return heuristicLookup.getOctileDistance(dx, dy);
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
    if ((from.row + from.col) % 2 == 0)
    {
        return euclideanDistance(from, to);
    }
    return 0.0f;
}

// FIXED RUBBER BANDING - Uses robust line-of-sight checking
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

        // Find the furthest point we can see using SAFE line-of-sight
        for (size_t testIndex = currentIndex + 1; testIndex < pathVec.size(); ++testIndex)
        {
            if (canSeeTargetSafe(pathVec[currentIndex], pathVec[testIndex]))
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

// OPTIMIZED VERSION: Use binary search instead of linear scan (for when line-of-sight is very fast)
void AStarPather::applyRubberBandingOptimized(WaypointList& path)
{
    if (path.size() <= 2) return;

    std::vector<Vec3> pathVec(path.begin(), path.end());
    WaypointList rubberbandedPath;
    Vec3 exactGoal = pathVec.back();

    rubberbandedPath.push_back(pathVec[0]);
    size_t currentIndex = 0;

    while (currentIndex < pathVec.size() - 1)
    {
        size_t furthestVisible = currentIndex;

        // OPTIMIZATION: Binary search for furthest visible point instead of linear scan
        size_t left = currentIndex + 1;
        size_t right = pathVec.size() - 1;

        while (left <= right)
        {
            size_t mid = left + (right - left) / 2;

            if (canSeeTargetSafe(pathVec[currentIndex], pathVec[mid]))
            {
                furthestVisible = mid;
                left = mid + 1;
            }
            else
            {
                if (mid == 0) break;
                right = mid - 1;
            }
        }

        if (furthestVisible > currentIndex)
        {
            currentIndex = furthestVisible;
            if (currentIndex < pathVec.size() - 1)
            {
                rubberbandedPath.push_back(pathVec[currentIndex]);
            }
        }
        else
        {
            currentIndex++;
            if (currentIndex < pathVec.size() - 1)
            {
                rubberbandedPath.push_back(pathVec[currentIndex]);
            }
        }
    }

    rubberbandedPath.push_back(exactGoal);
    path = std::move(rubberbandedPath);
}

// FIXED LINE-OF-SIGHT FUNCTIONS

// Main line-of-sight function - now uses the robust DDA method
bool AStarPather::canSeeTarget(const Vec3& from, const Vec3& to) const
{
    GridPos fromGrid = terrain->get_grid_position(from);
    GridPos toGrid = terrain->get_grid_position(to);

    // If start and end are the same, we can "see" it
    if (fromGrid.row == toGrid.row && fromGrid.col == toGrid.col)
    {
        return true;
    }

    // Use the robust DDA line tracing method
    return lineSegmentClearOfWallsDDA(from, to);
}

// OPTIMIZED version for when you want the fastest possible line-of-sight
bool AStarPather::canSeeTargetOptimized(const Vec3& from, const Vec3& to) const
{
    GridPos fromGrid = terrain->get_grid_position(from);
    GridPos toGrid = terrain->get_grid_position(to);

    if (fromGrid.row == toGrid.row && fromGrid.col == toGrid.col)
        return true;

    return lineSegmentClearOfWallsOptimized(from, to);
}

// SAFEST version - uses multiple validation methods
bool AStarPather::canSeeTargetSafe(const Vec3& from, const Vec3& to) const
{
    GridPos fromGrid = terrain->get_grid_position(from);
    GridPos toGrid = terrain->get_grid_position(to);

    // If start and end are the same, we can "see" it
    if (fromGrid.row == toGrid.row && fromGrid.col == toGrid.col)
    {
        return true;
    }

    // Use DDA method as primary check
    bool ddaClear = lineSegmentClearOfWallsDDA(from, to);

    // For critical paths, also validate with robust method
    if (ddaClear)
    {
        // Double-check with the robust intersection method for important connections
        float distance = (to - from).Length();
        if (distance > 3.0f) // Only double-check for longer connections
        {
            return lineSegmentClearOfWallsRobust(from, to);
        }
        return true;
    }

    return false;
}

// MOST ROBUST: DDA line tracing that checks every cell the line passes through
bool AStarPather::lineSegmentClearOfWallsDDA(const Vec3& start, const Vec3& end) const
{
    GridPos startGrid = terrain->get_grid_position(start);
    GridPos endGrid = terrain->get_grid_position(end);

    // Bresenham-like line algorithm to check every grid cell the line passes through
    int x0 = startGrid.col;
    int y0 = startGrid.row;
    int x1 = endGrid.col;
    int y1 = endGrid.row;

    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);
    int x = x0;
    int y = y0;

    int stepX = (x1 > x0) ? 1 : -1;
    int stepY = (y1 > y0) ? 1 : -1;
    int error = dx - dy;

    while (true)
    {
        // Check if current cell is valid and not a wall
        if (!terrain->is_valid_grid_position(y, x))
        {
            return false; // Out of bounds
        }

        if (terrain->is_wall(y, x))
        {
            return false; // Hit a wall
        }

        // Check if we've reached the destination
        if (x == x1 && y == y1)
        {
            break;
        }

        int error2 = 2 * error;

        if (error2 > -dy)
        {
            error -= dy;
            x += stepX;
        }

        if (error2 < dx)
        {
            error += dx;
            y += stepY;
        }
    }

    return true; // Line is clear
}

// OPTIMIZED VERSION: Use DDA algorithm instead of nested loops
bool AStarPather::lineSegmentClearOfWallsOptimized(const Vec3& start, const Vec3& end) const
{
    GridPos startGrid = terrain->get_grid_position(start);
    GridPos endGrid = terrain->get_grid_position(end);

    // Use DDA (Digital Differential Analyzer) algorithm - NO NESTED LOOPS
    int x0 = startGrid.col, y0 = startGrid.row;
    int x1 = endGrid.col, y1 = endGrid.row;

    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);
    int x = x0;
    int y = y0;

    int xInc = (x1 > x0) ? 1 : -1;
    int yInc = (y1 > y0) ? 1 : -1;
    int error = dx - dy;

    dx *= 2;
    dy *= 2;

    // Single loop iteration through line points
    while (true)
    {
        // Check if current cell is a wall
        if (terrain->is_valid_grid_position(y, x) && terrain->is_wall(y, x))
        {
            return false;
        }

        if (x == x1 && y == y1)
            break;

        if (error > 0)
        {
            x += xInc;
            error -= dy;
        }
        else
        {
            y += yInc;
            error += dx;
        }
    }

    return true;
}

// ROBUST: Grid-based line checking with proper intersection testing
bool AStarPather::lineSegmentClearOfWallsRobust(const Vec3& start, const Vec3& end) const
{
    GridPos startGrid = terrain->get_grid_position(start);
    GridPos endGrid = terrain->get_grid_position(end);

    // Calculate bounding box with proper padding
    int minRow = std::min(startGrid.row, endGrid.row) - 1;
    int maxRow = std::max(startGrid.row, endGrid.row) + 1;
    int minCol = std::min(startGrid.col, endGrid.col) - 1;
    int maxCol = std::max(startGrid.col, endGrid.col) + 1;

    // Clamp to map bounds
    minRow = std::max(0, minRow);
    minCol = std::max(0, minCol);
    maxRow = std::min(terrain->get_map_height() - 1, maxRow);
    maxCol = std::min(terrain->get_map_width() - 1, maxCol);

    // Check all cells in the bounding box
    for (int row = minRow; row <= maxRow; ++row)
    {
        for (int col = minCol; col <= maxCol; ++col)
        {
            // Skip non-wall cells
            if (!terrain->is_wall(row, col))
            {
                continue;
            }

            // Check if line segment intersects this wall cell
            if (lineIntersectsGridCell(start, end, row, col))
            {
                return false; // Line blocked by wall
            }
        }
    }

    return true; // Line is clear
}

// IMPROVED: Better line-cell intersection testing
bool AStarPather::lineIntersectsGridCell(const Vec3& lineStart, const Vec3& lineEnd, int gridRow, int gridCol) const
{
    // Get cell boundaries in world coordinates
    Vec3 cellCenter = terrain->get_world_position(gridRow, gridCol);
    float cellSize = Terrain::mapSizeInWorld / std::max(terrain->get_map_height(), terrain->get_map_width());
    float halfCell = cellSize * 0.5f;

    // Make walls slightly larger to prevent edge cases
    float wallPadding = cellSize * 0.1f; // 10% padding
    float expandedHalf = halfCell + wallPadding;

    // Cell bounds
    float minX = cellCenter.x - expandedHalf;
    float maxX = cellCenter.x + expandedHalf;
    float minZ = cellCenter.z - expandedHalf;
    float maxZ = cellCenter.z + expandedHalf;

    // Line segment endpoints
    float x1 = lineStart.x;
    float z1 = lineStart.z;
    float x2 = lineEnd.x;
    float z2 = lineEnd.z;

    // Quick rejection test - if both endpoints are on same side of any boundary, no intersection
    if ((x1 < minX && x2 < minX) || (x1 > maxX && x2 > maxX) ||
        (z1 < minZ && z2 < minZ) || (z1 > maxZ && z2 > maxZ))
    {
        return false;
    }

    // Quick acceptance test - if either endpoint is inside the cell, intersection occurs
    if ((x1 >= minX && x1 <= maxX && z1 >= minZ && z1 <= maxZ) ||
        (x2 >= minX && x2 <= maxX && z2 >= minZ && z2 <= maxZ))
    {
        return true;
    }

    // Line direction
    float dx = x2 - x1;
    float dz = z2 - z1;

    // Parametric line intersection with rectangle
    float tMinX, tMaxX, tMinZ, tMaxZ;

    // X-axis intersection
    if (std::abs(dx) < 1e-9f) // Vertical line
    {
        if (x1 < minX || x1 > maxX)
            return false;
        tMinX = 0.0f;
        tMaxX = 1.0f;
    }
    else
    {
        float invDx = 1.0f / dx;
        tMinX = (minX - x1) * invDx;
        tMaxX = (maxX - x1) * invDx;
        if (tMinX > tMaxX) std::swap(tMinX, tMaxX);
    }

    // Z-axis intersection
    if (std::abs(dz) < 1e-9f) // Horizontal line
    {
        if (z1 < minZ || z1 > maxZ)
            return false;
        tMinZ = 0.0f;
        tMaxZ = 1.0f;
    }
    else
    {
        float invDz = 1.0f / dz;
        tMinZ = (minZ - z1) * invDz;
        tMaxZ = (maxZ - z1) * invDz;
        if (tMinZ > tMaxZ) std::swap(tMinZ, tMaxZ);
    }

    // Find intersection of parameter ranges
    float tMin = std::max(tMinX, tMinZ);
    float tMax = std::min(tMaxX, tMaxZ);

    // Intersection exists if tMin <= tMax and overlaps with line segment [0,1]
    return (tMin <= tMax && tMin <= 1.0f && tMax >= 0.0f);
}

// LEGACY SUPPORT: Keep original functions for backward compatibility
bool AStarPather::lineSegmentClearOfWalls(const Vec3& start, const Vec3& end) const
{
    // Delegate to the new robust DDA method
    return lineSegmentClearOfWallsDDA(start, end);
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

// SMOOTHING AND PATH OPTIMIZATION FUNCTIONS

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

// DEBUG FUNCTIONS

void AStarPather::updateVisualDebugging(const PathRequest& request)
{
    if (!request.settings.debugColoring)
    {
        return;
    }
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

// Main debug function delegates to optimized version
void AStarPather::debugRubberBanding(const WaypointList& originalPath, const WaypointList& rubberbandedPath) const
{
    debugRubberBandingOptimized(originalPath, rubberbandedPath);
}

// OPTIMIZED VERSION: Use conditional compilation and batching
void AStarPather::debugRubberBandingOptimized(const WaypointList& originalPath, const WaypointList& rubberbandedPath) const
{
#ifdef DEBUG_PATHFINDING  // Only compile debug code in debug builds
    // Batch color updates instead of individual calls
    std::vector<std::pair<GridPos, Color>> colorUpdates;
    colorUpdates.reserve(originalPath.size() + rubberbandedPath.size());

    for (const auto& point : originalPath)
    {
        GridPos gridPos = terrain->get_grid_position(point);
        if (terrain->is_valid_grid_position(gridPos))
        {
            colorUpdates.emplace_back(gridPos, Colors::Orange);
        }
    }

    for (const auto& point : rubberbandedPath)
    {
        GridPos gridPos = terrain->get_grid_position(point);
        if (terrain->is_valid_grid_position(gridPos))
        {
            colorUpdates.emplace_back(gridPos, Colors::Red);
        }
    }

    // Apply all color updates in one batch
    for (const auto& update : colorUpdates)
    {
        terrain->set_color(update.first, update.second);
    }
#else
    // In release builds, do nothing to avoid debug overhead
    (void)originalPath;
    (void)rubberbandedPath;
#endif
}

// DEBUGGING: Visualize line-of-sight checks
void AStarPather::debugLineOfSight(const Vec3& from, const Vec3& to, bool canSee) const
{
    if (!terrain) return;

    GridPos fromGrid = terrain->get_grid_position(from);
    GridPos toGrid = terrain->get_grid_position(to);

    // Color the start and end points
    if (terrain->is_valid_grid_position(fromGrid))
    {
        terrain->set_color(fromGrid, canSee ? Colors::Green : Colors::Red);
    }

    if (terrain->is_valid_grid_position(toGrid))
    {
        terrain->set_color(toGrid, canSee ? Colors::Green : Colors::Red);
    }

    // Trace the line and color cells it passes through
    int x0 = fromGrid.col;
    int y0 = fromGrid.row;
    int x1 = toGrid.col;
    int y1 = toGrid.row;

    int dx = std::abs(x1 - x0);
    int dy = std::abs(y1 - y0);
    int x = x0;
    int y = y0;

    int stepX = (x1 > x0) ? 1 : -1;
    int stepY = (y1 > y0) ? 1 : -1;
    int error = dx - dy;

    while (true)
    {
        if (terrain->is_valid_grid_position(y, x))
        {
            if (terrain->is_wall(y, x))
            {
                terrain->set_color(y, x, Colors::Red); // Wall that blocks
            }
            else
            {
                terrain->set_color(y, x, Colors::Orange); // Clear cell
            }
        }

        if (x == x1 && y == y1) break;

        int error2 = 2 * error;
        if (error2 > -dy) { error -= dy; x += stepX; }
        if (error2 < dx) { error += dx; y += stepY; }
    }
}