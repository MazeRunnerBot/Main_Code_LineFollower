#ifndef TOF_SENSORS_H
#define TOF_SENSORS_H

#include <Arduino.h>
#include <Wire.h>
#include <VL53L0X.h>
#include "config.h"

// =============================================================================
// TOF SENSORS CLASS DEFINITION
// =============================================================================
class TOFSensors {
public:
    TOFSensors();

    // Coordinates the exact startup sequence of the three VL53L0X sensors.
    // Must be called BEFORE initializing TCS34725 or any other I2C sensor on 0x29.
    // Returns true if all sensors initialize successfully.
    bool init();

    // Read the current distances from all three sensors in millimeters (non-blocking)
    void readDistances(uint16_t& frontDistance, uint16_t& leftDistance, uint16_t& rightDistance);

    // Queries whether walls are physically present in front, left, and right directions.
    // Wall is considered present if measured distance < TOF_WALL_THRESHOLD_MM.
    void getWalls(bool& frontWall, bool& leftWall, bool& rightWall);

private:
    VL53L0X sensorFront;
    VL53L0X sensorLeft;
    VL53L0X sensorRight;
};

#endif // TOF_SENSORS_H
