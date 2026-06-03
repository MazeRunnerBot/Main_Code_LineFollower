#include "maze.h"

Maze::Maze() : width(0), height(0) {
    // Zero out the grid initially
    memset(grid, 0, sizeof(grid));
}

void Maze::init(uint8_t w, uint8_t h) {
    // Constrain dimensions to the maximum compiled limit
    width = (w > MAX_MAZE_SIZE) ? MAX_MAZE_SIZE : w;
    height = (h > MAX_MAZE_SIZE) ? MAX_MAZE_SIZE : h;

    clear();
}

void Maze::clear() {
    memset(grid, 0, sizeof(grid));

    // Establish outer boundaries. This is known prior to exploration.
    for (uint8_t x = 0; x < width; ++x) {
        // South boundary
        grid[x][0] |= WALL_SOUTH_MASK;
        // North boundary
        grid[x][height - 1] |= WALL_NORTH_MASK;
    }
    for (uint8_t y = 0; y < height; ++y) {
        // West boundary
        grid[0][y] |= WALL_WEST_MASK;
        // East boundary
        grid[width - 1][y] |= WALL_EAST_MASK;
    }
}

uint8_t Maze::getWallMask(Direction dir) const {
    switch (dir) {
        case DIR_NORTH: return WALL_NORTH_MASK;
        case DIR_EAST:  return WALL_EAST_MASK;
        case DIR_SOUTH: return WALL_SOUTH_MASK;
        case DIR_WEST:  return WALL_WEST_MASK;
    }
    return 0;
}

void Maze::setWall(uint8_t x, uint8_t y, Direction dir, bool present) {
    if (!isValid(x, y)) return;

    uint8_t mask = getWallMask(dir);
    if (present) {
        grid[x][y] |= mask;
    } else {
        grid[x][y] &= ~mask;
    }

    // Since walls are shared, update the neighbor cell as well
    Coordinate neighbor = getNeighbor({x, y}, dir);
    if (isValid(neighbor)) {
        uint8_t neighborMask = getWallMask(getOppositeDirection(dir));
        if (present) {
            grid[neighbor.x][neighbor.y] |= neighborMask;
        } else {
            grid[neighbor.x][neighbor.y] &= ~neighborMask;
        }
    }
}

bool Maze::hasWall(uint8_t x, uint8_t y, Direction dir) const {
    if (!isValid(x, y)) return true; // Treat out of bounds as a wall
    return (grid[x][y] & getWallMask(dir)) != 0;
}

void Maze::setVisited(uint8_t x, uint8_t y, bool visited) {
    if (!isValid(x, y)) return;
    if (visited) {
        grid[x][y] |= CELL_VISITED_MASK;
    } else {
        grid[x][y] &= ~CELL_VISITED_MASK;
    }
}

bool Maze::isVisited(uint8_t x, uint8_t y) const {
    if (!isValid(x, y)) return false;
    return (grid[x][y] & CELL_VISITED_MASK) != 0;
}

bool Maze::isValid(Coordinate coord) const {
    return isValid(coord.x, coord.y);
}

bool Maze::isValid(uint8_t x, uint8_t y) const {
    return (x < width) && (y < height);
}

Coordinate Maze::getNeighbor(Coordinate coord, Direction dir) const {
    Coordinate neighbor = coord;
    switch (dir) {
        case DIR_NORTH:
            neighbor.y++;
            break;
        case DIR_EAST:
            neighbor.x++;
            break;
        case DIR_SOUTH:
            neighbor.y--;
            break;
        case DIR_WEST:
            neighbor.x--;
            break;
    }
    return neighbor;
}

void Maze::printMaze() const {
    if (width == 0 || height == 0) {
        Serial.println("[Maze] Error: Unitialized dimensions.");
        return;
    }

    Serial.println(" --- Maze Map ASCII ---");
    // Draw cells from North (top y) down to South (bottom y = 0)
    for (int y = height - 1; y >= 0; --y) {
        // Draw North walls for this row of cells
        for (uint8_t x = 0; x < width; ++x) {
            Serial.print("+");
            if (hasWall(x, y, DIR_NORTH)) {
                Serial.print("---");
            } else {
                Serial.print("   ");
            }
        }
        Serial.println("+");

        // Draw West/East walls and contents (V = visited, . = unvisited)
        for (uint8_t x = 0; x < width; ++x) {
            if (hasWall(x, y, DIR_WEST)) {
                Serial.print("|");
            } else {
                Serial.print(" ");
            }
            if (isVisited(x, y)) {
                Serial.print(" V ");
            } else {
                Serial.print(" . ");
            }
        }
        // Final East wall of the row
        if (hasWall(width - 1, y, DIR_EAST)) {
            Serial.println("|");
        } else {
            Serial.println(" ");
        }
    }

    // Draw South walls of the bottom row (y = 0)
    for (uint8_t x = 0; x < width; ++x) {
        Serial.print("+");
        if (hasWall(x, 0, DIR_SOUTH)) {
            Serial.print("---");
        } else {
            Serial.print("   ");
        }
    }
    Serial.println("+");
}
