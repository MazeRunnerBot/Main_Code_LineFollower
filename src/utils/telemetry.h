#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <Arduino.h>
#include "robot/robot.h"

// =============================================================================
// TELEMETRY LOGGER CLASS DEFINITION
// =============================================================================
class TelemetryLogger {
public:
    // Formats and sends a structured JSON packet over Serial.
    // Can be captured by standard serial plotters or custom UI dashboards.
    static void send(
        uint32_t timestamp,
        RobotState state,
        Coordinate position,
        Direction heading,
        int16_t lineError,
        uint16_t distFront,
        uint16_t distLeft,
        uint16_t distRight,
        CheckpointColor color,
        int16_t speedLeft,
        int16_t speedRight
    );

    // Prints the discovered maze walls in a structured format for debugging.
    static void printMazeMap(const Maze& maze);
};

#endif // TELEMETRY_H
