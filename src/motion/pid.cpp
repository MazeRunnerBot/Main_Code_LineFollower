#include "pid.h"

PIDController::PIDController() 
    : integral(0.0f), 
      lastError(0), 
      hasLastError(false), 
      maxIntegralLimit(1000.0f) {
    // Clear active profile structures
    memset(&activeProfile, 0, sizeof(activeProfile));
}

void PIDController::setProfile(const PidProfile& profile) {
    activeProfile = profile;
    reset();
}

int16_t PIDController::calculate(int16_t error, float dt) {
    // Proportional Term
    float pTerm = activeProfile.kp * error;

    // Integral Term (with anti-windup clamping to prevent accumulation overshoot)
    if (activeProfile.ki > 0.0f) {
        // Integrate the error. Since dt is constant (~10ms) and folded into the 
        // ki coefficient, we perform sum integration.
        integral += error;
        integral = constrain(integral, -maxIntegralLimit, maxIntegralLimit);
    } else {
        integral = 0.0f;
    }
    float iTerm = activeProfile.ki * integral;

    // Derivative Term
    float dTerm = 0.0f;
    if (hasLastError) {
        // D component tracks change in error. To prevent high-frequency noise from 
        // dividing by tiny dt steps (which causes speed spikes), we calculate the 
        // difference directly (dt is folded into kd).
        dTerm = activeProfile.kd * (error - lastError);
    } else {
        hasLastError = true;
    }
    lastError = error;

    // Compute final PID correction value
    float correction = pTerm + iTerm + dTerm;

    return static_cast<int16_t>(correction);
}

void PIDController::reset() {
    integral = 0.0f;
    lastError = 0;
    hasLastError = false;
}
