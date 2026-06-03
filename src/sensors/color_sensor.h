#ifndef COLOR_SENSOR_H
#define COLOR_SENSOR_H

#include <Arduino.h>
#include <Wire.h>
#include <TCS34725.h>
#include "config.h"

// =============================================================================
// COLOR ENUMS & STRUCTURES
// =============================================================================
enum CheckpointColor {
    COLOR_NONE = 0,
    COLOR_RED  = 1,
    COLOR_GREEN = 2
};

// =============================================================================
// COLOR SENSOR CLASS DEFINITION
// =============================================================================
class ColorSensor {
public:
    ColorSensor();

    // Attaches the TCS34725 sensor to the shared I2C bus (Wire).
    // Configures integration time (33ms) and gain (1X).
    // Must be called AFTER the VL53L0X sensors have been re-addressed at boot.
    bool init();

    // Polls the sensor and updates the confirmed color based on a 5-reading filter.
    // Call in the sensor task loop (50Hz).
    // Returns the newly updated confirmed color.
    CheckpointColor update();

    // Retrieves the currently confirmed checkpoint color
    CheckpointColor getConfirmedColor() const { return confirmedColor; }

    // Manual reset of color history
    void reset();

    // Helper to get raw RGB color values for telemetry
    void getRawRGB(float& r, float& g, float& b) const;

private:
    TCS34725 tcs;

    CheckpointColor confirmedColor;
    
    // Internal counters to confirm color detection after 5 consecutive matches
    uint8_t redMatchCount;
    uint8_t greenMatchCount;
    uint8_t noneMatchCount;

    // Latest raw RGB values
    float rawR;
    float rawG;
    float rawB;

    // Helper to classify a single RGB reading into a temporary color state
    CheckpointColor classifyColor(float r, float g, float b) const;
};

#endif // COLOR_SENSOR_H
