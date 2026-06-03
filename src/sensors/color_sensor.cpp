#include "color_sensor.h"

ColorSensor::ColorSensor() 
    : confirmedColor(COLOR_NONE), 
      redMatchCount(0), 
      greenMatchCount(0), 
      noneMatchCount(0), 
      rawR(0.0f), 
      rawG(0.0f), 
      rawB(0.0f) {}

bool ColorSensor::init() {
    Serial.println("[ColorSensor] Initializing TCS34725 color sensor...");

    // Attach to the default shared Wire (I2C) instance.
    // Address defaults to 0x29.
    if (!tcs.attach(Wire)) {
        Serial.println("[ColorSensor] Error: TCS34725 sensor not found on I2C bus.");
        return false;
    }

    // Set integration time. 33ms is selected for rapid color detection.
    // This allows the sensor to complete a cycle fast enough for the 50Hz task.
    tcs.integrationTime(33.0f);

    // Set Gain. GAIN_1X is chosen because the sensor is facing the bright white floor 
    // and close color bands, avoiding sensor saturation.
    tcs.gain(TCS34725::Gain::X01);

    Serial.println("[ColorSensor] TCS34725 initialized successfully.");
    return true;
}

CheckpointColor ColorSensor::classifyColor(float r, float g, float b) const {
    // Red checkpoint detection: High Red, low Green and Blue
    if (r >= RED_THRESH_R_MIN && g <= RED_THRESH_G_MAX && b <= RED_THRESH_B_MAX) {
        return COLOR_RED;
    }
    
    // Green checkpoint detection: High Green, low Red and Blue
    if (r <= GREEN_THRESH_R_MAX && g >= GREEN_THRESH_G_MIN && b <= GREEN_THRESH_B_MAX) {
        return COLOR_GREEN;
    }

    // Default: no checkpoint line (over white floor or black navigation line)
    return COLOR_NONE;
}

CheckpointColor ColorSensor::update() {
    // Check if the sensor has completed a new measurement cycle
    if (tcs.available()) {
        TCS34725::Color color = tcs.color();
        rawR = color.r;
        rawG = color.g;
        rawB = color.b;

        CheckpointColor currentSample = classifyColor(rawR, rawG, rawB);

        // Run the 5 consecutive matching filter
        if (currentSample == COLOR_RED) {
            redMatchCount++;
            greenMatchCount = 0;
            noneMatchCount = 0;

            if (redMatchCount >= COLOR_CONFIRM_READINGS) {
                confirmedColor = COLOR_RED;
            }
        } 
        else if (currentSample == COLOR_GREEN) {
            greenMatchCount++;
            redMatchCount = 0;
            noneMatchCount = 0;

            if (greenMatchCount >= COLOR_CONFIRM_READINGS) {
                confirmedColor = COLOR_GREEN;
            }
        } 
        else {
            noneMatchCount++;
            redMatchCount = 0;
            greenMatchCount = 0;

            if (noneMatchCount >= COLOR_CONFIRM_READINGS) {
                confirmedColor = COLOR_NONE;
            }
        }
    }

    return confirmedColor;
}

void ColorSensor::reset() {
    confirmedColor = COLOR_NONE;
    redMatchCount = 0;
    greenMatchCount = 0;
    noneMatchCount = 0;
}

void ColorSensor::getRawRGB(float& r, float& g, float& b) const {
    r = rawR;
    g = rawG;
    b = rawB;
}
