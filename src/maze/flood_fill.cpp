#include "flood_fill.h"

FloodFill::FloodFill(const Maze& maze) : maze(maze) {
    // Fill distance array with unvisited placeholder
    memset(distances, 255, sizeof(distances));
}

void FloodFill::setTargets(const std::vector<Coordinate>& t) {
    targets = t;
}

void FloodFill::compute() {
    // Initialize distances to maximum (unreachable)
    memset(distances, 255, sizeof(distances));
    queue.clear();

    if (targets.empty()) {
        Serial.println("[FloodFill] Warning: No targets defined.");
        return;
    }

    // Seed targets with distance 0 and push them onto the queue
    for (const auto& target : targets) {
        if (maze.isValid(target)) {
            distances[target.x][target.y] = 0;
            queue.push(target);
        }
    }

    // BFS Queue processing loop
    while (!queue.empty()) {
        Coordinate curr = queue.pop();
        uint8_t currDist = distances[curr.x][curr.y];

        // Check all 4 neighboring directions
        for (int d = 0; d < 4; ++d) {
            Direction dir = static_cast<Direction>(d);
            
            // If there's no wall separating the cell from its neighbor
            if (!maze.hasWall(curr.x, curr.y, dir)) {
                Coordinate neighbor = maze.getNeighbor(curr, dir);
                
                if (maze.isValid(neighbor)) {
                    // If we found a shorter path to this neighbor
                    if (distances[neighbor.x][neighbor.y] > currDist + 1) {
                        distances[neighbor.x][neighbor.y] = currDist + 1;
                        queue.push(neighbor);
                    }
                }
            }
        }
    }
}

Direction FloodFill::getNextDirection(Coordinate curr, Direction currentHeading) const {
    uint8_t minDistance = 255;
    Direction bestDir = currentHeading;
    bool found = false;

    // Track available moves that match minimum distance
    bool validMoves[4] = {false, false, false, false};

    for (int d = 0; d < 4; ++d) {
        Direction dir = static_cast<Direction>(d);

        if (!maze.hasWall(curr.x, curr.y, dir)) {
            Coordinate neighbor = maze.getNeighbor(curr, dir);
            if (maze.isValid(neighbor)) {
                uint8_t dist = distances[neighbor.x][neighbor.y];
                if (dist < minDistance) {
                    minDistance = dist;
                    found = true;
                }
            }
        }
    }

    if (!found) {
        // Fallback: If trapped or error, return opposite direction (U-turn)
        return getOppositeDirection(currentHeading);
    }

    // Build the list of directions that achieve the min distance
    uint8_t matchCount = 0;
    for (int d = 0; d < 4; ++d) {
        Direction dir = static_cast<Direction>(d);
        if (!maze.hasWall(curr.x, curr.y, dir)) {
            Coordinate neighbor = maze.getNeighbor(curr, dir);
            if (maze.isValid(neighbor) && distances[neighbor.x][neighbor.y] == minDistance) {
                validMoves[d] = true;
                matchCount++;
            }
        }
    }

    // Tie-breaker rules:
    // 1. If going Straight keeps us on the shortest path, go Straight
    if (validMoves[currentHeading]) {
        return currentHeading;
    }

    // 2. Prioritize Left turn over Right turn to keep search deterministic
    Direction leftDir = static_cast<Direction>((static_cast<int>(currentHeading) + 3) % 4);
    if (validMoves[leftDir]) {
        return leftDir;
    }

    // 3. Right turn
    Direction rightDir = static_cast<Direction>((static_cast<int>(currentHeading) + 1) % 4);
    if (validMoves[rightDir]) {
        return rightDir;
    }

    // 4. Backtrack (U-Turn) if it is the only way out
    Direction backDir = getOppositeDirection(currentHeading);
    if (validMoves[backDir]) {
        return backDir;
    }

    // Ultimate fallback: search for the first matching direction
    for (int d = 0; d < 4; ++d) {
        if (validMoves[d]) {
            return static_cast<Direction>(d);
        }
    }

    return currentHeading;
}

uint8_t FloodFill::getDistance(uint8_t x, uint8_t y) const {
    if (!maze.isValid(x, y)) return 255;
    return distances[x][y];
}

void FloodFill::printDistances() const {
    uint8_t h = maze.getHeight();
    uint8_t w = maze.getWidth();

    if (w == 0 || h == 0) {
        Serial.println("[FloodFill] Error: Unitialized maze.");
        return;
    }

    Serial.println(" --- Flood Fill Distances ---");
    for (int y = h - 1; y >= 0; --y) {
        for (uint8_t x = 0; x < w; ++x) {
            uint8_t dist = distances[x][y];
            if (dist == 255) {
                Serial.print("  # ");
            } else {
                char buf[5];
                snprintf(buf, sizeof(buf), "%3d ", dist);
                Serial.print(buf);
            }
        }
        Serial.println();
    }
}
