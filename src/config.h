#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// =============================================================================
// I2C BUS CONFIGURATION
// =============================================================================
// YD-ESP32-S3 default I2C pins.
// If the physical wiring uses different pins, change these.
#define I2C_SDA_PIN               8
#define I2C_SCL_PIN               9
#define I2C_FREQ                  400000U // 400kHz Fast Mode I2C

// =============================================================================
// I2C DEVICE ADDRESSES
// =============================================================================
#define ADDR_TCS34725             0x29  // Default RGB sensor address
#define ADDR_GROVE_MOTOR          0x14  // Grove TB6612FNG driver default address

// VL53L0X target addresses after readdressing at boot
#define ADDR_TOF_FRONT            0x30
#define ADDR_TOF_LEFT             0x31
#define ADDR_TOF_RIGHT            0x32

// =============================================================================
// GPIO PIN ASSIGNMENTS
// =============================================================================
// QTR-8 reflectance sensor array pins (8 analog inputs)
// Must support analog reading (ADC1/ADC2). Change to match physical PCB layout.
extern const uint8_t QTR_PINS[8];

// VL53L0X XSHUT pins (Moved to digital-only pins to free up ADC1/2 for QTR-8)
#define PIN_XSHUT_FRONT           35
#define PIN_XSHUT_LEFT            36
#define PIN_XSHUT_RIGHT           37

// Peripherals
#define PIN_BUZZER                38  // Active buzzer pin (Moved to digital-only pin)
#define PIN_BUTTON                0   // ESP32 Boot button (GPIO 0)

// RGB LED (3 digital/PWM pins, moved to digital-only pins)
#define PIN_LED_RED               39
#define PIN_LED_GREEN             40
#define PIN_LED_BLUE              41

// Hardware Encoders (N20 Motors, PCNT hardware pins)
// ESP32-S3 hardware PCNT requires A (pulse) and B (control/direction) channels
#define PIN_LEFT_ENC_A            15
#define PIN_LEFT_ENC_B            16
#define PIN_RIGHT_ENC_A           17
#define PIN_RIGHT_ENC_B           18

// =============================================================================
// NAVIGATION & MAZE CONFIGURATION
// =============================================================================
#define MAX_MAZE_SIZE             16    // Max supported grid dimensions (e.g. 16x16)
#define CELL_SIZE_MM              300   // 30cm x 30cm maze cell size
#define BLACK_LINE_WIDTH_MM       15    // 1.5cm centered black line

// PCNT Encoder Calibration (Adjust these empirically based on wheel/gear size)
// For N20 motors (e.g., 30:1 or 50:1 gear ratio with 12 PPR encoder, quadrature)
// Formula: Ticks = PPR * GearRatio * 4 (if using 4x encoding)
// Adjust ticks if the robot overshoots/undershoots cells or turns.
#define ENCODER_TICKS_PER_CELL    1200  // Number of ticks to travel exactly 30cm straight
#define ENCODER_TICKS_90_DEG      320   // Number of ticks for a tight 90-degree pivot turn
#define ENCODER_TOLERANCE         15    // Acceptable encoder tick error window

// =============================================================================
// PID LINE-FOLLOWING PROFILES
// =============================================================================
// Note: Error is derived from QTR-8 readLineBlack() which spans 0 to 7000.
// Center line = 3500. Error range = -3500 to +3500.
// Adjust KP to respond faster/slower to deviations.
// Adjust KD to damp oscillations. Keep KI very low/zero to avoid windup on curves.

struct PidProfile {
    float kp;
    float ki;
    float kd;
    int16_t baseSpeed;  // Speed of wheels on straight lines (0 to 255)
    int16_t maxSpeed;   // Maximum speed limit (0 to 255)
};

// Profile for Exploration (Phase 1): Slow, stable, conservative to avoid wall crashes
const PidProfile PID_EXPLORE = {
    .kp = 0.045f,       // Moderate correction
    .ki = 0.000f,       // No accumulation (avoid windup)
    .kd = 0.250f,       // High damping to keep movement smooth
    .baseSpeed = 100,   // Conservative speed
    .maxSpeed = 140
};

// Profile for Speed Run (Phase 2): Aggressive, fast, high torque
const PidProfile PID_SPRINT = {
    .kp = 0.075f,       // Strong correction
    .ki = 0.0002f,      // Micro accumulation to power through friction
    .kd = 0.400f,       // Damp high-speed oscillations
    .baseSpeed = 190,   // High-speed sprint
    .maxSpeed = 240
};

// =============================================================================
// SENSOR THRESHOLDS & TIMINGS
// =============================================================================
// Wall detection distance threshold in millimeters for VL53L0X
// If distance to wall is less than 250mm, the wall is considered present.
#define TOF_WALL_THRESHOLD_MM     250 

// Intersection detection: threshold on QTR raw readings (0-1000)
// High values mean sensor is over a dark line.
#define QTR_LINE_THRESHOLD        650  // Above this value is considered black line

// Color Sensor RGB Targets (TCS34725 normalized float output: 0.0 - 255.0)
// Target thresholds for Red and Green bands.
// Calibrate these by placing the robot on the actual bands and reading telemetry.
#define COLOR_CONFIRM_READINGS    5    // Number of consecutive readings needed
#define RED_THRESH_R_MIN          150.0f
#define RED_THRESH_G_MAX          80.0f
#define RED_THRESH_B_MAX          80.0f

#define GREEN_THRESH_R_MAX        80.0f
#define GREEN_THRESH_G_MIN        130.0f
#define GREEN_THRESH_B_MAX        110.0f

// =============================================================================
// DUAL-CORE TASK CONFIGURATION
// =============================================================================
#define CORE_SENSORS              0   // Core 0 processes all sensor reads (50Hz)
#define CORE_NAV                  1   // Core 1 processes navigation, PID, motors (100Hz)

#define SENSOR_TASK_RATE_HZ       50
#define NAV_TASK_RATE_HZ          100

#endif // CONFIG_H
