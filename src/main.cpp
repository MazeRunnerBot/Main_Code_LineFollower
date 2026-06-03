#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "robot/robot.h"

// =============================================================================
// GLOBAL INSTANCES
// =============================================================================
Robot robot;

// Task handles for FreeRTOS tasks
TaskHandle_t SensorTaskHandle = NULL;
TaskHandle_t NavTaskHandle = NULL;

// =============================================================================
// FREERTOS TASK DEFINITIONS
// =============================================================================

// Sensor Task: Runs at 50Hz on Core 0. Polls and filters all physical inputs.
void sensorTaskCode(void* parameter) {
    Serial.print("[System] SensorTask running on Core ");
    Serial.println(xPortGetCoreID());

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(1000 / SENSOR_TASK_RATE_HZ); // 20ms

    for (;;) {
        robot.sensorTaskStep();
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

// Navigation Task: Runs at 100Hz on Core 1. Executes State Machine, PID and motor commands.
void navTaskCode(void* parameter) {
    Serial.print("[System] NavTask running on Core ");
    Serial.println(xPortGetCoreID());

    TickType_t xLastWakeTime = xTaskGetTickCount();
    const TickType_t xFrequency = pdMS_TO_TICKS(1000 / NAV_TASK_RATE_HZ); // 10ms

    for (;;) {
        robot.navTaskStep();
        vTaskDelayUntil(&xLastWakeTime, xFrequency);
    }
}

// =============================================================================
// STANDARD ARDUINO ENTRY POINTS
// =============================================================================

void setup() {
    // Start high-speed serial interface
    Serial.begin(115200);
    delay(1000); // Give serial terminal time to attach
    Serial.println("\n=========================================");
    Serial.println("  POLYMAZE 2026 ROBOT FIRMWARE BOOTING   ");
    Serial.println("=========================================");

    // Initialize the shared hardware I2C bus.
    // Configures SDA and SCL pins at fast 400kHz speed.
    Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN, I2C_FREQ);

    // Bootstrap robot subsystem drivers
    if (!robot.init()) {
        Serial.println("[System] Critical Error: Boot aborted due to subsystem failure.");
        // Sound error alert (continuous low beep)
        pinMode(PIN_BUZZER, OUTPUT);
        while (true) {
            digitalWrite(PIN_BUZZER, HIGH);
            delay(100);
            digitalWrite(PIN_BUZZER, LOW);
            delay(100);
        }
    }

    Serial.println("[System] Spawning FreeRTOS tasks...");

    // 1. Spawn the Sensor polling task on Core 0 (Priority 1)
    xTaskCreatePinnedToCore(
        sensorTaskCode,      // Function implementing the task
        "SensorTask",        // Task name
        4096,                // Stack size in words (16KB)
        NULL,                // Parameter passed to task
        1,                   // Task priority (1 = lower priority)
        &SensorTaskHandle,   // Task handle
        CORE_SENSORS         // Core ID (0)
    );

    // 2. Spawn the Navigation & PID task on Core 1 (Priority 2)
    // Runs at priority 2 to ensure real-time motor adjustments have preemptive preference
    xTaskCreatePinnedToCore(
        navTaskCode,
        "NavTask",
        8192,                // Stack size (32KB for A* memory allocation)
        NULL,
        2,                   // Task priority (2 = higher priority)
        &NavTaskHandle,
        CORE_NAV             // Core ID (1)
    );

    Serial.println("[System] Boot sequence complete. Main loop entering wait.");
}

void loop() {
    // The main loop runs on Core 1 at priority 1 (lower than NavTask).
    // We utilize it to monitor the Boot Button, freeing the real-time NavTask 
    // from processing button debouncing delays.
    if (robot.isButtonPressed()) {
        robot.handleButtonPress();
        
        // Block until button is released to prevent repeated trigger signals
        while (robot.isButtonPressed()) {
            delay(10);
        }
    }

    // Yield CPU time to allow IDLE tasks to clean up memory
    delay(10);
}