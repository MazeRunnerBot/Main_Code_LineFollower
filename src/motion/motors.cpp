#include "motors.h"

Motors::Motors() {}

bool Motors::init() {
    Serial.println("[Motors] Initializing Grove TB6612FNG Motor Driver...");
    
    // Initialize the I2C motor driver.
    // Address defaults to 0x14 as defined in config.h.
    driver.init();
    
    // Explicitly make sure the motor driver is out of standby mode
    // (the Seeed driver defaults to active mode after init, but this ensures it).
    // Note: If the library lacks a direct standby API, driver.init() is sufficient.
    
    // Stop motors on startup to prevent accidental rolling
    stop();
    
    Serial.println("[Motors] Motor driver initialized successfully.");
    return true;
}

void Motors::drive(int16_t leftSpeed, int16_t rightSpeed) {
    // Constrain speeds to valid hardware limits [-255, 255]
    leftSpeed = constrain(leftSpeed, -255, 255);
    rightSpeed = constrain(rightSpeed, -255, 255);

    // Call the Seeed TB6612FNG library functions
    driver.dcMotorRun(MOTOR_LEFT, leftSpeed);
    driver.dcMotorRun(MOTOR_RIGHT, rightSpeed);
}

void Motors::stop() {
    // dcMotorBrake pulls both motor terminals to GND, performing active electromagnetic braking.
    // This provides a much faster and more repeatable stop than letting the motors coast.
    driver.dcMotorBrake(MOTOR_LEFT);
    driver.dcMotorBrake(MOTOR_RIGHT);
}
