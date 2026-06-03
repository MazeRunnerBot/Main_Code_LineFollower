#ifndef MOTORS_H
#define MOTORS_H

#include <Arduino.h>
#include <Wire.h>
#include <Grove_Motor_Driver_TB6612FNG.h>
#include "config.h"

// =============================================================================
// MOTOR CHANNEL MAPPINGS
// =============================================================================
// Map physical left/right motors to Driver Channels.
// If the physical wiring is swapped (e.g. left wheel spins when right commanded),
// swap these mappings.
#define MOTOR_LEFT                  MOTOR_CHB
#define MOTOR_RIGHT                 MOTOR_CHA

// =============================================================================
// MOTORS CLASS DEFINITION
// =============================================================================
class Motors {
public:
    Motors();

    // Initializes the Grove TB6612FNG driver over the shared I2C bus.
    // Address defaults to 0x14. Must be called after Wire.begin().
    bool init();

    // Drive left and right motors at specified speeds (-255 to 255).
    // Positive speeds move forward, negative speeds move backward.
    void drive(int16_t leftSpeed, int16_t rightSpeed);

    // Apply active braking to both motors to stop immediately.
    // Recommended over coasting for precise maze positioning.
    void stop();

    // Command both motors to run forward at the same speed.
    void forward(int16_t speed) { drive(speed, speed); }

    // Command both motors to run backward at the same speed.
    void backward(int16_t speed) { drive(-speed, -speed); }

private:
    MotorDriver driver;
};

#endif // MOTORS_H
