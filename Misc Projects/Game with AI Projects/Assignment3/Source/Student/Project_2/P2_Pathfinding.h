#pragma once
#include "Misc/PathfindingDetails.hpp"
#include <vector>
#include <queue>

// Node states for efficient clearing
enum class NodeState : unsigned char
{
    UNVISITED = 0,
    OPEN = 1,
    CLOSED = 2
};

// CONSERVATIVE grid node structure - keep original layout but add optimization
struct GridNode
{
    GridNode* parent;           // Parent node for path reconstruction
    float givenCost;           // g(x) - cost from start
    float finalCost;           // f(x) = g(x) + h(x)
    GridPos gridPos;           // Node's position in grid
    NodeState state;           // Current state of the node
    unsigned int searchID;     // ID to invalidate old data without clearing
    unsigned char validNeighbors; // NEW: precomputed neighbor bitmask

    GridNode() : parent(nullptr), givenCost(0.0f), finalCost(0.0f),
        gridPos{ -1, -1 }, state(NodeState::UNVISITED), searchID(0), validNeighbors(0) {}
};

// Comparator for priority queue (min-heap based on finalCost)
struct NodeComparator
{
    bool operator()(const GridNode* a, const GridNode* b) const
    {
        return a->finalCost > b->finalCost; // Min-heap
    }
};

// Heuristic lookup table class for performance optimization
class HeuristicLookup
{
private:
    static constexpr int MAX_DISTANCE = 100; // Adjust based on max map size
    float octileLookup[MAX_DISTANCE][MAX_DISTANCE];

public:
    HeuristicLookup();
    float getOctileDistance(int dx, int dy) const;
};

class AStarPather
{
public:
    AStarPather();
    ~AStarPather();

    // Core interface - DO NOT MODIFY SIGNATURES
    bool initialize();
    void shutdown();
    PathResult compute_path(PathRequest& request);

private:
    // Grid representation
    std::vector<std::vector<GridNode>> grid;
    unsigned int currentSearchID;

    // Open list as priority queue
    std::priority_queue<GridNode*, std::vector<GridNode*>, NodeComparator> openList;

    // Precomputed constants for performance
    static constexpr float SQRT2 = 1.41421356f;
    static constexpr float GRID_UNIT_DISTANCE = 1.5f;  // FIXED: Correct threshold

    // SAFE neighbor arrays: Cardinals first (0-3), diagonals last (4-7)
    static constexpr int NEIGHBOR_OFFSETS[8][2] = {
        {-1,  0}, // North (cardinal)
        { 1,  0}, // South (cardinal)
        { 0,  1}, // East (cardinal)
        { 0, -1}, // West (cardinal)
        {-1,  1}, // Northeast (diagonal)
        {-1, -1}, // Northwest (diagonal)
        { 1,  1}, // Southeast (diagonal)
        { 1, -1}  // Southwest (diagonal)
    };

    // Movement costs: Cardinals = 1.0, diagonals = sqrt(2)
    static constexpr float MOVEMENT_COSTS[8] = {
        1.0f, 1.0f, 1.0f, 1.0f,    // Cardinals
        SQRT2, SQRT2, SQRT2, SQRT2  // Diagonals
    };

    // Core pathfinding functions
    bool performAStar(PathRequest& request);
    PathResult performAStarWithResult(PathRequest& request);
    void initializeSearch(const GridPos& start, const GridPos& goal, const PathRequest& request);
    void clearOpenList();
    bool isValidAndWalkable(int row, int col) const;
    void addToOpenList(GridNode* node, GridNode* parent, float newGivenCost,
        const GridPos& nodePos, const GridPos& goal, const PathRequest& request);
    void reconstructPath(GridNode* goalNode, PathRequest& request);

    // OPTIMIZED neighbor processing functions
    void processNeighbors(GridNode* current, const GridPos& goal, const PathRequest& request);
    void processNeighborsOptimized(GridNode* current, const GridPos& goal, const PathRequest& request);
    void processNeighborsFallback(GridNode* current, const GridPos& goal, const PathRequest& request);

    // Speed optimization: precompute valid neighbors (OPTIMIZED VERSION)
    void precomputeNeighbors();

    // OPTIMIZED heuristic calculations
    float calculateHeuristic(const GridPos& from, const GridPos& to, Heuristic type) const;
    float calculateHeuristicOptimized(const GridPos& from, const GridPos& to, Heuristic type) const;
    float octileDistance(const GridPos& from, const GridPos& to) const;
    float chebyshevDistance(const GridPos& from, const GridPos& to) const;
    float manhattanDistance(const GridPos& from, const GridPos& to) const;
    float euclideanDistance(const GridPos& from, const GridPos& to) const;
    float inconsistentHeuristic(const GridPos& from, const GridPos& to) const;

    // FIXED post-processing functions
    void applyRubberBanding(WaypointList& path);
    void applyRubberBandingOptimized(WaypointList& path);
    void applySmoothing(WaypointList& path);

    // FIXED line-of-sight functions
    bool canSeeTarget(const Vec3& from, const Vec3& to) const;
    bool canSeeTargetOptimized(const Vec3& from, const Vec3& to) const;
    bool canSeeTargetSafe(const Vec3& from, const Vec3& to) const;
    bool lineSegmentClearOfWalls(const Vec3& start, const Vec3& end) const;
    bool lineSegmentClearOfWallsOptimized(const Vec3& start, const Vec3& end) const;
    bool lineSegmentClearOfWallsDDA(const Vec3& start, const Vec3& end) const;
    bool lineSegmentClearOfWallsRobust(const Vec3& start, const Vec3& end) const;
    bool lineSegmentClearOfWallsBoundingBox(const Vec3& start, const Vec3& end) const;
    bool linePassesThroughCell(const Vec3& lineStart, const Vec3& lineEnd, int gridRow, int gridCol) const;
    bool lineIntersectsAABB(const Vec3& lineStart, const Vec3& lineEnd, int gridRow, int gridCol) const;
    bool lineIntersectsGridCell(const Vec3& lineStart, const Vec3& lineEnd, int gridRow, int gridCol) const;

    // FIXED smoothing helper functions
    void addSplinePoints(WaypointList& path);
    void ensureMinimumSpacing(WaypointList& path);
    void optimizeMovementPattern(WaypointList& path);
    void optimizePathMovement(WaypointList& path);

    // OPTIMIZED debug helpers
    void debugRubberBanding(const WaypointList& originalPath, const WaypointList& rubberbandedPath) const;
    void debugRubberBandingOptimized(const WaypointList& originalPath, const WaypointList& rubberbandedPath) const;
    void debugLineOfSight(const Vec3& from, const Vec3& to, bool canSee) const;

    // Visual debugging
    void updateVisualDebugging(const PathRequest& request);

    // Map change listener
    void onMapChange();

    // Static heuristic lookup instance
    static HeuristicLookup heuristicLookup;
};