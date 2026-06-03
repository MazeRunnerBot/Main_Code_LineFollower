#ifndef MAZE_H
#define MAZE_H

#include <Arduino.h>
#include "config.h"

// =============================================================================
// MAZE DIRECTIONS & MATH
// =============================================================================
enum Direction {
    DIR_NORTH = 0, // y + 1
    DIR_EAST  = 1, // x + 1
    DIR_SOUTH = 2, // y - 1
    DIR_WEST  = 3  // x - 1
};

// Returns the opposite direction. Useful for backtracking and bidirectional relations.
inline Direction getOppositeDirection(Direction dir) {
    return static_cast<Direction>((static_cast<int>(dir) + 2) % 4);
}

// =============================================================================
// COORDINATE STRUCT
// =============================================================================
struct Coordinate {
    uint8_t x;
    uint8_t y;

    bool operator==(const Coordinate& other) const {
        return (x == other.x) && (y == other.y);
    }

    bool operator!=(const Coordinate& other) const {
        return !(*this == other);
    }
};

// Returns the direction from one coordinate to an adjacent coordinate
inline Direction getDirection(Coordinate from, Coordinate to) {
    if (to.x > from.x) return DIR_EAST;
    if (to.x < from.x) return DIR_WEST;
    if (to.y > from.y) return DIR_NORTH;
    if (to.y < from.y) return DIR_SOUTH;
    return DIR_NORTH; // Fallback
}

// =============================================================================
// WALL BITMASKS
// =============================================================================
// Bitmasks used to store cell properties in a single byte
#define WALL_NORTH_MASK  (1 << 0) // Bit 0: North wall
#define WALL_EAST_MASK   (1 << 1) // Bit 1: East wall
#define WALL_SOUTH_MASK  (1 << 2) // Bit 2: South wall
#define WALL_WEST_MASK   (1 << 3) // Bit 3: West wall
#define CELL_VISITED_MASK (1 << 4) // Bit 4: Visited flag

// =============================================================================
// MAZE CLASS DEFINITION
// =============================================================================
class Maze {
public:
    Maze();

    // Initializes/resets the maze size and configures outer boundaries
    void init(uint8_t width, uint8_t height);

    // Getters for dimensions
    uint8_t getWidth() const { return width; }
    uint8_t getHeight() const { return height; }

    // Wall state accessors. Will automatically update neighbor cells to maintain consistency.
    void setWall(uint8_t x, uint8_t y, Direction dir, bool present);
    bool hasWall(uint8_t x, uint8_t y, Direction dir) const;

    // Visited flags
    void setVisited(uint8_t x, uint8_t y, bool visited);
    bool isVisited(uint8_t x, uint8_t y) const;

    // Utilities
    bool isValid(Coordinate coord) const;
    bool isValid(uint8_t x, uint8_t y) const;
    Coordinate getNeighbor(Coordinate coord, Direction dir) const;
    
    // Reset all walls (except outer boundaries) and visited flags
    void clear();

    // Prints the maze grid to Serial in ASCII art format for debugging
    void printMaze() const;

private:
    uint8_t width;
    uint8_t height;
    
    // 2D grid containing wall and visited masks. 
    // Static allocation avoids heap fragmentation on the ESP32.
    uint8_t grid[MAX_MAZE_SIZE][MAX_MAZE_SIZE];

    // Helper to get wall mask corresponding to direction
    uint8_t getWallMask(Direction dir) const;
};

#endif // MAZE_H
