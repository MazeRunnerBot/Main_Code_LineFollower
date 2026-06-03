#include "encoder.h"

Encoder::Encoder() 
    : leftAccumulatedCount(0), 
      rightAccumulatedCount(0) {}

void Encoder::init() {
    Serial.println("[Encoder] Configuring ESP32-S3 Hardware PCNT units...");

    // =============================================================================
    // LEFT ENCODER CONFIGURATION (PCNT UNIT 0)
    // =============================================================================
    pcnt_config_t configLeft;
    configLeft.pulse_gpio_num = PIN_LEFT_ENC_A;
    configLeft.ctrl_gpio_num  = PIN_LEFT_ENC_B;
    // Set response when control input (B) is LOW: keep default counting direction
    configLeft.lctrl_mode     = PCNT_MODE_KEEP;      
    // Set response when control input (B) is HIGH: reverse counting direction
    configLeft.hctrl_mode     = PCNT_MODE_REVERSE;   
    // Count up on rising edge of Pulse input (A)
    configLeft.pos_mode       = PCNT_COUNT_INC;      
    // Count down on falling edge of Pulse input (A)
    // Combined with REVERSE on control HIGH, this decodes both edges, achieving 2x resolution
    configLeft.neg_mode       = PCNT_COUNT_DEC;      
    // Hardware high/low limits (standard 16-bit bounds)
    configLeft.counter_h_lim  = 32767;
    configLeft.counter_l_lim  = -32768;
    configLeft.unit           = PCNT_UNIT_0;
    configLeft.channel        = PCNT_CHANNEL_0;

    // Apply configuration to Unit 0
    pcnt_unit_config(&configLeft);

    // Configure input noise filter (avoids fake transitions due to electrical noise)
    // Filter value is in APB clock cycles (80MHz). 100 cycles = 1.25 microseconds.
    pcnt_set_filter_value(PCNT_UNIT_0, 100);
    pcnt_filter_enable(PCNT_UNIT_0);

    // =============================================================================
    // RIGHT ENCODER CONFIGURATION (PCNT UNIT 1)
    // =============================================================================
    pcnt_config_t configRight;
    configRight.pulse_gpio_num = PIN_RIGHT_ENC_A;
    configRight.ctrl_gpio_num  = PIN_RIGHT_ENC_B;
    configRight.lctrl_mode     = PCNT_MODE_KEEP;
    configRight.hctrl_mode     = PCNT_MODE_REVERSE;
    configRight.pos_mode       = PCNT_COUNT_INC;
    configRight.neg_mode       = PCNT_COUNT_DEC;
    configRight.counter_h_lim  = 32767;
    configRight.counter_l_lim  = -32768;
    configRight.unit           = PCNT_UNIT_1;
    configRight.channel        = PCNT_CHANNEL_0;

    // Apply configuration to Unit 1
    pcnt_unit_config(&configRight);

    // Configure noise filter for Unit 1
    pcnt_set_filter_value(PCNT_UNIT_1, 100);
    pcnt_filter_enable(PCNT_UNIT_1);

    // =============================================================================
    // BOOTSTRAP INITIALIZATION
    // =============================================================================
    // Enable GPIO pullups on encoder inputs to ensure stable signals if open-drain
    pinMode(PIN_LEFT_ENC_A, INPUT_PULLUP);
    pinMode(PIN_LEFT_ENC_B, INPUT_PULLUP);
    pinMode(PIN_RIGHT_ENC_A, INPUT_PULLUP);
    pinMode(PIN_RIGHT_ENC_B, INPUT_PULLUP);

    // Clear and start both counters
    reset();

    Serial.println("[Encoder] Hardware PCNT encoders configured successfully.");
}

int32_t Encoder::updateUnitCount(pcnt_unit_t unit, int32_t& accumulator) {
    int16_t hwValue = 0;
    
    // 1. Read the 16-bit hardware pulse counter
    pcnt_get_counter_value(unit, &hwValue);
    
    // 2. Clear the hardware counter immediately to reset the accumulation range.
    // This ensures we never overflow the hardware 16-bit limits (-32768 to 32767)
    // because we poll at 100Hz and max ticks per 10ms is ~50.
    pcnt_counter_clear(unit);
    
    // 3. Accumulate the difference in our 32-bit software tracker
    accumulator += hwValue;
    
    return accumulator;
}

int32_t Encoder::getLeftCount() {
    return updateUnitCount(PCNT_UNIT_0, leftAccumulatedCount);
}

int32_t Encoder::getRightCount() {
    return updateUnitCount(PCNT_UNIT_1, rightAccumulatedCount);
}

void Encoder::resetLeft() {
    pcnt_counter_clear(PCNT_UNIT_0);
    leftAccumulatedCount = 0;
}

void Encoder::resetRight() {
    pcnt_counter_clear(PCNT_UNIT_1);
    rightAccumulatedCount = 0;
}

void Encoder::reset() {
    resetLeft();
    resetRight();
}
