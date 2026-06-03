#ifndef PID_H
#define PID_H

#include <Arduino.h>
#include "config.h"

// =============================================================================
// PID CLASS DEFINITION
// =============================================================================
class PIDController {
public:
    PIDController();

    // Configure the PID controller using a specific speed/gain profile
    void setProfile(const PidProfile& profile);

    // Calculates the motor speed correction based on the current line tracking error.
    // Error is position - 3500 (spanning from -3500 to 3500).
    // dt is the elapsed time step in seconds (e.g., 0.010 for a 100Hz task).
    // Returns a speed adjustment offset.
    int16_t calculate(int16_t error, float dt);

    // Resets the accumulated integral error and previous error.
    // Must be called when transitioning states or stopping.
    void reset();

    // Getters for active profile values
    int16_t getBaseSpeed() const { return activeProfile.baseSpeed; }
    int16_t getMaxSpeed() const { return activeProfile.maxSpeed; }

private:
    PidProfile activeProfile;

    float integral;
    int16_t lastError;
    bool hasLastError;

    // Maximum limit to clamp the accumulated integral term (anti-windup limit)
    float maxIntegralLimit;
};

#endif // PID_H
