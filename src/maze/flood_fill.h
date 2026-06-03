#ifndef FLOOD_FILL_H
#define FLOOD_FILL_H

#include <Arduino.h>
#include <vector>
#include "maze.h"

// =============================================================================
// FLOOD FILL CLASS DEFINITION
// =============================================================================
class FloodFill {
public:
    // Takes a reference to the shared Maze map
    explicit FloodFill(const Maze& maze);

    // Set the list of target coordinates (supports single or multiple cells, e.g. center block)
    void setTargets(const std::vector<Coordinate>& targets);

    // Recomputes the distance grid based on currently known walls
    void compute();

    // Returns the next optimal direction to move from the current cell.
    // In case of distance ties, it uses the current heading to prioritize going straight,
    // reducing unnecessary mechanical pivots.
    Direction getNextDirection(Coordinate curr, Direction currentHeading) const;

    // Get calculated distance for a cell
    uint8_t getDistance(uint8_t x, uint8_t y) const;
    uint8_t getDistance(Coordinate coord) const { return getDistance(coord.x, coord.y); }

    // Visualizes the computed distance grid via Serial
    void printDistances() const;

private:
    const Maze& maze;
    std::vector<Coordinate> targets;
    
    // Distance array mapping cells to their step count from target(s)
    uint8_t distances[MAX_MAZE_SIZE][MAX_MAZE_SIZE];

    // Helper queue structure for Flood Fill BFS
    // Using static array as a circular queue to avoid dynamic memory allocations in task loops.
    struct Queue {
        Coordinate data[MAX_MAZE_SIZE * MAX_MAZE_SIZE];
        int head = 0;
        int tail = 0;

        void push(Coordinate c) {
            data[tail] = c;
            tail = (tail + 1) % (MAX_MAZE_SIZE * MAX_MAZE_SIZE);
        }

        Coordinate pop() {
            Coordinate c = data[head];
            head = (head + 1) % (MAX_MAZE_SIZE * MAX_MAZE_SIZE);
            return c;
        }

        bool empty() const {
            return head == tail;
        }

        void clear() {
            head = 0;
            tail = 0;
        }
    } queue;
};

#endif // FLOOD_FILL_H
