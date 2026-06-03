#ifndef IR_ARRAY_H
#define IR_ARRAY_H

#include <Arduino.h>
#include <QTRSensors.h>
#include "config.h"

// =============================================================================
// IR ARRAY CLASS DEFINITION
// =============================================================================
class IRArray {
public:
    IRArray();

    // Initializes the QTRSensors instance with analog pins from config.h
    void init();

    // Runs a single calibration step. Call repeatedly while rotating the robot.
    void calibrateStep();

    // Read the line position (0 to 7000) and calculate the PID error
    // Error = position - 3500 (Center is 3500)
    int16_t getLineError();

    // Check if the robot is currently over a dead end (all sensors see white)
    bool isDeadEnd() const;

    // Check if the robot is over an intersection (detects left, right, or cross branches)
    // Returns true if multiple outer sensors read black.
    bool isIntersection(bool& leftBranch, bool& rightBranch, bool& straightBranch) const;

    // Get raw calibrated readings (0 to 1000 per sensor)
    const uint16_t* getSensorValues() const { return sensorValues; }

    // Reset calibration values (for recalibration)
    void resetCalibration();

private:
    QTRSensors qtr;
    
    // Mutable array because readLineBlack modifies it
    mutable uint16_t sensorValues[8];
    
    // Last read line position
    uint16_t lastPosition;
};

#endif // IR_ARRAY_H
