#include "tof_sensors.h"

TOFSensors::TOFSensors() {}

bool TOFSensors::init() {
    Serial.println("[TOF] Initializing sensors and reassigning addresses...");

    // 1. Pull all VL53L0X XSHUT pins LOW to reset/shutdown all sensors.
    // This removes them from the I2C bus temporarily.
    pinMode(PIN_XSHUT_FRONT, OUTPUT);
    pinMode(PIN_XSHUT_LEFT, OUTPUT);
    pinMode(PIN_XSHUT_RIGHT, OUTPUT);

    digitalWrite(PIN_XSHUT_FRONT, LOW);
    digitalWrite(PIN_XSHUT_LEFT, LOW);
    digitalWrite(PIN_XSHUT_RIGHT, LOW);
    delay(15); // Allow H/W reset to complete

    // 2. Enable Front VL53L0X and assign address 0x30
    digitalWrite(PIN_XSHUT_FRONT, HIGH);
    delay(10); // Wait for bootup
    sensorFront.setBus(&Wire);
    if (!sensorFront.init()) {
        Serial.println("[TOF] Error: Failed to initialize Front ToF sensor.");
        return false;
    }
    sensorFront.setAddress(ADDR_TOF_FRONT);
    Serial.print("[TOF] Front sensor assigned to I2C address 0x");
    Serial.println(ADDR_TOF_FRONT, HEX);

    // 3. Enable Left VL53L0X and assign address 0x31
    digitalWrite(PIN_XSHUT_LEFT, HIGH);
    delay(10); // Wait for bootup
    sensorLeft.setBus(&Wire);
    if (!sensorLeft.init()) {
        Serial.println("[TOF] Error: Failed to initialize Left ToF sensor.");
        return false;
    }
    sensorLeft.setAddress(ADDR_TOF_LEFT);
    Serial.print("[TOF] Left sensor assigned to I2C address 0x");
    Serial.println(ADDR_TOF_LEFT, HEX);

    // 4. Enable Right VL53L0X and assign address 0x32
    digitalWrite(PIN_XSHUT_RIGHT, HIGH);
    delay(10); // Wait for bootup
    sensorRight.setBus(&Wire);
    if (!sensorRight.init()) {
        Serial.println("[TOF] Error: Failed to initialize Right ToF sensor.");
        return false;
    }
    sensorRight.setAddress(ADDR_TOF_RIGHT);
    Serial.print("[TOF] Right sensor assigned to I2C address 0x");
    Serial.println(ADDR_TOF_RIGHT, HEX);

    // 5. Configure measurement profiles for continuous, fast, non-blocking readings.
    // Setting measurement timing budget to 20ms (standard is 33ms) for rapid 50Hz acquisition.
    sensorFront.setMeasurementTimingBudget(20000);
    sensorLeft.setMeasurementTimingBudget(20000);
    sensorRight.setMeasurementTimingBudget(20000);

    // Start continuous back-to-back measurements
    sensorFront.startContinuous();
    sensorLeft.startContinuous();
    sensorRight.startContinuous();

    Serial.println("[TOF] All ToF sensors initialized successfully.");
    return true;
}

void TOFSensors::readDistances(uint16_t& frontDistance, uint16_t& leftDistance, uint16_t& rightDistance) {
    // readRangeContinuousMillimeters is non-blocking and returns the latest range value
    frontDistance = sensorFront.readRangeContinuousMillimeters();
    leftDistance = sensorLeft.readRangeContinuousMillimeters();
    rightDistance = sensorRight.readRangeContinuousMillimeters();

    // Check for sensor reading timeout errors
    if (sensorFront.timeoutOccurred()) {
        Serial.println("[TOF] Warning: Front sensor read timeout!");
    }
    if (sensorLeft.timeoutOccurred()) {
        Serial.println("[TOF] Warning: Left sensor read timeout!");
    }
    if (sensorRight.timeoutOccurred()) {
        Serial.println("[TOF] Warning: Right sensor read timeout!");
    }
}

void TOFSensors::getWalls(bool& frontWall, bool& leftWall, bool& rightWall) {
    uint16_t front = 0, left = 0, right = 0;
    readDistances(front, left, right);

    // A wall is present if the obstacle is closer than the configured cell wall threshold (250mm).
    // If a sensor times out, the reading defaults to 65535, which safely translates to NO wall.
    frontWall = (front < TOF_WALL_THRESHOLD_MM);
    leftWall = (left < TOF_WALL_THRESHOLD_MM);
    rightWall = (right < TOF_WALL_THRESHOLD_MM);
}
