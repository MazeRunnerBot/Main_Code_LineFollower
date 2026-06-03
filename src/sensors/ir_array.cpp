#include "ir_array.h"

// Define the pin array in the implementation file to satisfy the extern declaration in config.h.
// Pins: 1, 2, 3, 4, 5, 6, 7 are ADC1, 14 is ADC2 on the YD-ESP32-S3 board.
const uint8_t QTR_PINS[8] = { 1, 2, 3, 4, 5, 6, 7, 14 };

IRArray::IRArray() : lastPosition(3500) {
    memset(sensorValues, 0, sizeof(sensorValues));
}

void IRArray::init() {
    qtr.setTypeAnalog();
    qtr.setSensorPins(QTR_PINS, 8);
    
    // Warm up the sensor readings array
    for (int i = 0; i < 8; ++i) {
        sensorValues[i] = 0;
    }
}

void IRArray::calibrateStep() {
    qtr.calibrate();
}

int16_t IRArray::getLineError() {
    // readLineBlack reads calibrated values and returns line position (0 to 7000)
    // 0 = line is directly under sensor 0 (left)
    // 3500 = line is centered under sensors 3 and 4
    // 7000 = line is directly under sensor 7 (right)
    lastPosition = qtr.readLineBlack(sensorValues);
    
    // Error spans from -3500 (too far left) to +3500 (too far right)
    return static_cast<int16_t>(lastPosition) - 3500;
}

bool IRArray::isDeadEnd() const {
    // A dead end is defined as all sensors reading white (meaning no line is present).
    // Calibrated readings range from 0 (white) to 1000 (black).
    // If all sensors read below 150, the line has terminated.
    for (int i = 0; i < 8; ++i) {
        if (sensorValues[i] > 150) {
            return false; 
        }
    }
    return true;
}

bool IRArray::isIntersection(bool& leftBranch, bool& rightBranch, bool& straightBranch) const {
    // Read the current sensor state.
    // Index 0 and 1 are the leftmost outer sensors.
    // Index 6 and 7 are the rightmost outer sensors.
    // Index 3 and 4 are the center sensors.
    leftBranch = (sensorValues[0] > QTR_LINE_THRESHOLD || sensorValues[1] > QTR_LINE_THRESHOLD);
    rightBranch = (sensorValues[6] > QTR_LINE_THRESHOLD || sensorValues[7] > QTR_LINE_THRESHOLD);
    straightBranch = (sensorValues[3] > QTR_LINE_THRESHOLD || sensorValues[4] > QTR_LINE_THRESHOLD);

    // If either outer left or outer right sensors detect a line, we are crossing an intersection
    // (a turn, T-junction, or cross).
    return (leftBranch || rightBranch);
}

void IRArray::resetCalibration() {
    qtr.resetCalibration();
}
