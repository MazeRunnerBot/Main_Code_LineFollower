#include "astar.h"
#include <cmath>

AStar::AStar(const Maze& maze) : maze(maze) {
    // Default costs from user specification
    straightCost = 1.0f;
    turnCost = 2.5f; 
}

void AStar::setCosts(float sCost, float tCost) {
    straightCost = sCost;
    turnCost = tCost;
}

float AStar::getTransitionCost(Direction currHeading, Direction nextHeading) const {
    if (currHeading == nextHeading) {
        // Going straight
        return straightCost;
    }
    
    if (nextHeading == getOppositeDirection(currHeading)) {
        // U-turn (180 degrees) -> requires two 90deg pivots + straight cell transition
        return straightCost + (2.0f * turnCost);
    }
    
    // Perpendicular turn (90 degrees left or right) -> one pivot + straight cell transition
    return straightCost + turnCost;
}

float AStar::heuristic(Coordinate a, const std::vector<Coordinate>& goals) const {
    if (goals.empty()) return 0.0f;
    
    float minH = 1e9f;
    for (const auto& goal : goals) {
        // Manhattan distance in grid cells
        float h = (std::abs((int)a.x - (int)goal.x) + std::abs((int)a.y - (int)goal.y)) * straightCost;
        if (h < minH) {
            minH = h;
        }
    }
    return minH;
}

AStarPath AStar::search(Coordinate start, Direction startHeading, const std::vector<Coordinate>& goals) {
    AStarPath resultPath;
    if (goals.empty()) {
        Serial.println("[AStar] Error: Goal list empty.");
        return resultPath;
    }

    uint8_t w = maze.getWidth();
    uint8_t h = maze.getHeight();

    // 3D dynamic programming tables allocating (x, y, heading) state space
    // gScore: stores minimum cost to arrive at cell (x, y) facing direction d
    float gScore[MAX_MAZE_SIZE][MAX_MAZE_SIZE][4];
    AStarParent parents[MAX_MAZE_SIZE][MAX_MAZE_SIZE][4];
    bool closed[MAX_MAZE_SIZE][MAX_MAZE_SIZE][4];

    // Initialize state-space tables
    for (uint8_t x = 0; x < w; ++x) {
        for (uint8_t y = 0; y < h; ++y) {
            for (uint8_t d = 0; d < 4; ++d) {
                gScore[x][y][d] = 1e9f;
                closed[x][y][d] = false;
                parents[x][y][d].isValid = false;
            }
        }
    }

    MinHeap openSet;
    openSet.clear();

    // Initialize start state
    gScore[start.x][start.y][startHeading] = 0.0f;
    openSet.push({start, startHeading, heuristic(start, goals)});

    bool foundGoal = false;
    Coordinate finalGoalCoord = start;
    Direction finalGoalHeading = startHeading;

    while (!openSet.empty()) {
        AStarState curr = openSet.pop();

        // Check if we reached any goal cell
        for (const auto& goal : goals) {
            if (curr.coord == goal) {
                foundGoal = true;
                finalGoalCoord = curr.coord;
                finalGoalHeading = curr.heading;
                break;
            }
        }
        if (foundGoal) break;

        if (closed[curr.coord.x][curr.coord.y][curr.heading]) continue;
        closed[curr.coord.x][curr.coord.y][curr.heading] = true;

        // Explore neighbors by attempting transitions in all 4 headings
        for (int d = 0; d < 4; ++d) {
            Direction dir = static_cast<Direction>(d);
            
            // Check if there is a wall blocking transition from current cell in this direction
            if (!maze.hasWall(curr.coord.x, curr.coord.y, dir)) {
                Coordinate neighbor = maze.getNeighbor(curr.coord, dir);
                
                if (maze.isValid(neighbor)) {
                    // Compute cost to transition from current orientation to target orientation
                    float cost = getTransitionCost(curr.heading, dir);
                    float tentativeG = gScore[curr.coord.x][curr.coord.y][curr.heading] + cost;

                    if (tentativeG < gScore[neighbor.x][neighbor.y][dir]) {
                        gScore[neighbor.x][neighbor.y][dir] = tentativeG;
                        parents[neighbor.x][neighbor.y][dir] = {curr.coord, curr.heading, true};
                        
                        float fScore = tentativeG + heuristic(neighbor, goals);
                        openSet.push({neighbor, dir, fScore});
                    }
                }
            }
        }
    }

    // If path is found, reconstruct by tracing parents backwards
    if (foundGoal) {
        std::vector<Coordinate> tempCells;
        std::vector<Direction> tempHeadings;

        Coordinate tempCoord = finalGoalCoord;
        Direction tempHeading = finalGoalHeading;

        // Trace backward from the final state
        while (true) {
            tempCells.push_back(tempCoord);
            tempHeadings.push_back(tempHeading);

            AStarParent p = parents[tempCoord.x][tempCoord.y][tempHeading];
            if (!p.isValid) break; // Reached start node

            tempCoord = p.coord;
            tempHeading = p.heading;
        }

        // Reverse to orient path from start to goal
        int len = tempCells.size();
        resultPath.cells.resize(len);
        resultPath.headings.resize(len);
        for (int i = 0; i < len; ++i) {
            resultPath.cells[i] = tempCells[len - 1 - i];
            resultPath.headings[i] = tempHeadings[len - 1 - i];
        }

        resultPath.cost = gScore[finalGoalCoord.x][finalGoalCoord.y][finalGoalHeading];
    } else {
        Serial.println("[AStar] Path not found.");
    }

    return resultPath;
}
