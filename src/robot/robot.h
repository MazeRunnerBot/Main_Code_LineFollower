#ifndef ROBOT_H
#define ROBOT_H

#include <Arduino.h>
#include "config.h"
#include "maze/maze.h"
#include "maze/flood_fill.h"
#include "maze/astar.h"
#include "sensors/ir_array.h"
#include "sensors/tof_sensors.h"
#include "sensors/color_sensor.h"
#include "motion/motors.h"
#include "motion/pid.h"
#include "motion/encoder.h"

// =============================================================================
// ROBOT STATES
// =============================================================================
enum RobotState {
    STATE_IDLE = 0,
    STATE_CALIBRATE = 1,
    STATE_EXPLORE = 2,
    STATE_CHECKPOINT = 3,
    STATE_SPRINT = 4,
    STATE_FINISH = 5
};

// =============================================================================
// THREAD-SAFE SHARED DATA STRUCTURE
// =============================================================================
struct SharedData {
    // Sensor data written by Core 0 (50Hz), read by Core 1 (100Hz)
    int16_t lineError;
    bool isDeadEnd;
    bool leftBranch;
    bool rightBranch;
    bool straightBranch;
    bool isIntersection;

    uint16_t distFront;
    uint16_t distLeft;
    uint16_t distRight;
    bool frontWall;
    bool leftWall;
    bool rightWall;

    CheckpointColor rawColor;
    CheckpointColor confirmedColor;

    // Robot status written by Core 1 (100Hz), read by Core 0 (50Hz)
    RobotState robotState;
    Coordinate currentCell;
    Direction currentHeading;
};

// =============================================================================
// ROBOT CLASS DEFINITION
// =============================================================================
class Robot {
public:
    Robot();

    // Initializes all hardware subsystems and sets up pin modes.
    // Must be called in Arduino setup() after Wire.begin() and Serial.begin().
    bool init();

    // Core 0 Task loop step (50Hz) - Polls and filters raw sensor data, controls LEDs.
    void sensorTaskStep();

    // Core 1 Task loop step (100Hz) - Runs the state machine, PID, and motor driving.
    void navTaskStep();

    // Helpers to manage button interactions
    bool isButtonPressed() const;
    void handleButtonPress();

    // Getters for telemetry debugging
    RobotState getState() const { return currentState; }
    Coordinate getPosition() const { return currentCell; }
    Direction getHeading() const { return currentHeading; }
    const Maze& getMaze() const { return maze; }

private:
    // Core Hardware/Algorithm Components
    Maze maze;
    FloodFill floodFill;
    AStar astar;

    IRArray irArray;
    TOFSensors tofSensors;
    ColorSensor colorSensor;
    Motors motors;
    PIDController pid;
    Encoder encoder;

    // State Variables
    RobotState currentState;
    RobotState previousState; // Used to resume after checkpoints
    Coordinate currentCell;
    Direction currentHeading;

    bool isExplored;          // Flag indicating if maze has been mapped
    std::vector<Coordinate> centerTargets;

    // Speed-run A* path tracking
    AStarPath sprintPath;
    size_t pathIndex;

    // FreeRTOS Synchronization
    SemaphoreHandle_t sharedDataMutex;
    SharedData sharedData;

    // Calibration and Checkpoint step counters
    uint32_t calibrationCounter;
    uint32_t checkpointCounter;
    uint32_t finishBeeperCounter;

    // Track motor speeds for logging
    int16_t latestLeftSpeed;
    int16_t latestRightSpeed;

    // Dynamic Turn execution helper
    // Blocks/controls movement inside Core 1 until a turn completes via encoders.
    void executePivotTurn(Direction targetDir);

    // Sound alert helpers using the buzzer
    void beepBuzzer(uint32_t frequency, uint32_t durationMs);
    void handleFinalWhistle();
};

#endif // ROBOT_H
