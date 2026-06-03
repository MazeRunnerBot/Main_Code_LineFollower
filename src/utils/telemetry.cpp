#include "telemetry.h"

void TelemetryLogger::send(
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
) {
    // 1. Resolve State String
    const char* stateStr = "UNKNOWN";
    switch (state) {
        case STATE_IDLE:       stateStr = "IDLE";       break;
        case STATE_CALIBRATE:  stateStr = "CALIBRATE";  break;
        case STATE_EXPLORE:    stateStr = "EXPLORE";    break;
        case STATE_CHECKPOINT: stateStr = "CHECKPOINT"; break;
        case STATE_SPRINT:     stateStr = "SPRINT";     break;
        case STATE_FINISH:     stateStr = "FINISH";     break;
    }

    // 2. Resolve Heading String
    const char* headingStr = "UNKNOWN";
    switch (heading) {
        case DIR_NORTH: headingStr = "NORTH"; break;
        case DIR_EAST:  headingStr = "EAST";  break;
        case DIR_SOUTH: headingStr = "SOUTH"; break;
        case DIR_WEST:  headingStr = "WEST";  break;
    }

    // 3. Resolve Color String
    const char* colorStr = "NONE";
    switch (color) {
        case COLOR_RED:   colorStr = "RED";   break;
        case COLOR_GREEN: colorStr = "GREEN"; break;
        case COLOR_NONE:  colorStr = "NONE";  break;
    }

    // 4. Output compact, flat JSON line
    Serial.print("{\"t\":");
    Serial.print(timestamp);
    Serial.print(",\"state\":\"");
    Serial.print(stateStr);
    Serial.print("\",\"x\":");
    Serial.print(position.x);
    Serial.print(",\"y\":");
    Serial.print(position.y);
    Serial.print(",\"heading\":\"");
    Serial.print(headingStr);
    Serial.print("\",\"error\":");
    Serial.print(lineError);
    Serial.print(",\"tof_f\":");
    Serial.print(distFront);
    Serial.print(",\"tof_l\":");
    Serial.print(distLeft);
    Serial.print(",\"tof_r\":");
    Serial.print(distRight);
    Serial.print(",\"color\":\"");
    Serial.print(colorStr);
    Serial.print("\",\"mot_l\":");
    Serial.print(speedLeft);
    Serial.print(",\"mot_r\":");
    Serial.print(speedRight);
    Serial.println("}");
}

void TelemetryLogger::printMazeMap(const Maze& maze) {
    Serial.println("=========================================");
    Serial.println("MAZE MAP TELEMETRY DUMP:");
    maze.printMaze();
    Serial.println("=========================================");
}
