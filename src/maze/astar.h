#ifndef ASTAR_H
#define ASTAR_H

#include <Arduino.h>
#include <vector>
#include "maze.h"

// =============================================================================
// ASTAR DATA STRUCTURES
// =============================================================================
struct AStarState {
    Coordinate coord;
    Direction heading;
    float fScore;

    // Helper for priority comparisons
    bool operator>(const AStarState& other) const {
        return fScore > other.fScore;
    }
};

struct AStarPath {
    std::vector<Coordinate> cells;  // Coordinates along the path
    std::vector<Direction> headings; // Headings at each step
    float cost = 0.0f;              // Total calculated weighted cost
};

// Parent tracker used to reconstruct the path
struct AStarParent {
    Coordinate coord;
    Direction heading;
    bool isValid;

    AStarParent() : coord{0, 0}, heading(DIR_NORTH), isValid(false) {}
    AStarParent(Coordinate c, Direction h, bool v) : coord(c), heading(h), isValid(v) {}
};

// =============================================================================
// ASTAR CLASS DEFINITION
// =============================================================================
class AStar {
public:
    explicit AStar(const Maze& maze);

    // Configures the straight cell cost and perpendicular turn penalty cost
    void setCosts(float straightCost, float turnCost);

    // Computes the optimal path from start to any of the target goal cells
    AStarPath search(Coordinate start, Direction startHeading, const std::vector<Coordinate>& goals);

private:
    const Maze& maze;
    float straightCost = 1.0f;
    float turnCost = 2.5f; // Turn cost is 2.5x straight cost as per spec

    // Helper: Manhattan heuristic to the nearest goal cell
    float heuristic(Coordinate a, const std::vector<Coordinate>& goals) const;

    // Helper: Calculate transition cost between entering in currHeading and exiting in nextHeading
    float getTransitionCost(Direction currHeading, Direction nextHeading) const;

    // Open set: Simple binary heap or sorted list. Since state space is small
    // (16x16x4 = 1024 max), we can maintain a sorted vector or perform linear checks.
    // For ESP32-S3, a simple binary heap is implemented to ensure rapid execution.
    class MinHeap {
    public:
        void push(AStarState state) {
            heap.push_back(state);
            push_up(heap.size() - 1);
        }

        AStarState pop() {
            AStarState root = heap[0];
            heap[0] = heap.back();
            heap.pop_back();
            if (!heap.empty()) {
                push_down(0);
            }
            return root;
        }

        bool empty() const {
            return heap.empty();
        }

        void clear() {
            heap.clear();
        }

    private:
        std::vector<AStarState> heap;

        void push_up(int idx) {
            while (idx > 0) {
                int p = (idx - 1) / 2;
                if (heap[idx].fScore >= heap[p].fScore) break;
                std::swap(heap[idx], heap[p]);
                idx = p;
            }
        }

        void push_down(int idx) {
            int size = heap.size();
            while (2 * idx + 1 < size) {
                int left = 2 * idx + 1;
                int right = left + 1;
                int smallest = left;
                if (right < size && heap[right].fScore < heap[left].fScore) {
                    smallest = right;
                }
                if (heap[idx].fScore <= heap[smallest].fScore) break;
                std::swap(heap[idx], heap[smallest]);
                idx = smallest;
            }
        }
    };
};

#endif // ASTAR_H
