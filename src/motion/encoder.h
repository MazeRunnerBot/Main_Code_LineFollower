#ifndef ENCODER_H
#define ENCODER_H

#include <Arduino.h>
#include "driver/pcnt.h"
#include "config.h"

// =============================================================================
// ENCODER CLASS DEFINITION
// =============================================================================
class Encoder {
public:
    Encoder();

    // Initializes ESP32-S3 hardware PCNT units for left and right encoders.
    // Unit 0 is assigned to Left Encoder, Unit 1 to Right Encoder.
    void init();

    // Returns the accumulated 32-bit signed counts for Left and Right encoders.
    // Automatically handles hardware 16-bit counter clearance to prevent overflows.
    // Call periodically in the navigation task (100Hz).
    int32_t getLeftCount();
    int32_t getRightCount();

    // Resets the counts of the individual encoders to 0
    void resetLeft();
    void resetRight();
    void reset(); // Resets both

private:
    // Software accumulators to expand 16-bit hardware values to 32-bit
    int32_t leftAccumulatedCount;
    int32_t rightAccumulatedCount;

    // Helper to update and retrieve the count for a specific PCNT unit
    int32_t updateUnitCount(pcnt_unit_t unit, int32_t& accumulator);
};

#endif // ENCODER_H
