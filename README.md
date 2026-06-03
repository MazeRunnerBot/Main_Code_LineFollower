# Main_Code_LineFollower (version 1 for A star algo)
# Walkthrough: PolyMaze 2026 Robot Firmware

This walkthrough documents the final firmware implementation for the **POLYMAZE 2026** competition robot, developed on the **YD-ESP32-S3 N16R8** microcontroller using PlatformIO in VS Code. All code has been successfully integrated, optimized, and validated through compilation.

---

## 1. Summary of Accomplishments

All modules of the robot firmware have been successfully implemented:
*   **Dual-Core Execution Pattern**: Spawns two distinct FreeRTOS tasks:
    *   **Core 0 (50Hz Sensor Task)**: Runs at a 20ms interval. Handles analog reads, digital ToF range scans, TCS34725 color checkpoint band checking, and indicator LED color writing.
    *   **Core 1 (100Hz Navigation Task)**: Runs at a 10ms interval. Executes the PID loop, state machine flow, motor speed calculations, and grid transitions.
*   **Thread Safety**: Synchronizes sensor readings and commands between Core 0 and Core 1 using a FreeRTOS Mutex (`sharedDataMutex`).
*   **Sequential I2C Bootstrap**: Resolves the address conflict where all three VL53L0X ToF sensors and the TCS34725 color sensor share I2C address `0x29`. It sequentially cycles `XSHUT` pins at startup to remap ToF sensors to `0x30`, `0x31`, and `0x32` before initializing the color sensor.
*   **PCNT Hardware Encoders**: Configures the native ESP32-S3 Pulse Counter (PCNT) units for quadrature counting (Phase A and B) on both rising and falling edges (2x resolution), featuring a hardware noise filter and 32-bit software accumulators.
*   **Maze Exploration (Flood Fill)**: BFS-based flood fill with tie-breaking rules (prioritizes straight paths when distance is equal) to explore cells and record walls.
*   **A* Speed Run**: Employs an A* state-space search algorithm `(x, y, heading)` with turn-cost penalties (2.5x weight) to compute the fastest sprint path.
*   **Active Speed Telemetry**: Outputs flat, compact JSON packets over Serial at 5Hz to log state, coordinate position, heading, IR line errors, ToF wall distances, checkpoint bands, and wheel speeds.

---

## 2. Compilation and Validation Results

The firmware was compiled successfully using the PlatformIO compiler chain. The build metrics are as follows:

*   **Platform**: Espressif32 @ 6.4.0 (Arduino framework v2.0.11)
*   **Board**: YD-ESP32-S3-N16R8 (`esp32-s3-devkitc-1`)
*   **RAM Usage**: **6.5%** (21,268 bytes used out of 327,680 bytes)
*   **Flash Usage**: **10.2%** (342,473 bytes used out of 3,342,336 bytes)

### Build Command Output
```text
Checking size C:\tmp_build\esp32-s3-devkitc-1\firmware.elf
RAM:   [=         ]   6.5% (used 21268 bytes from 327680 bytes)
Flash: [=         ]  10.2% (used 342473 bytes from 3342336 bytes)
Building C:\tmp_build\esp32-s3-devkitc-1\firmware.bin
esptool.py v4.5.1
Creating esp32s3 image...
Merged 2 ELF sections
Successfully created esp32s3 image.
========================= [SUCCESS] Took 71.37 seconds =========================
```

> [!NOTE]
> Setting `build_dir = C:\tmp_build` in `platformio.ini` keeps compilation paths short, preventing Windows shell limitations from interrupting builds.

---

## 3. Physical Wiring Reference

Based on resolving conflicts between the ADC channels and digital pins, the updated GPIO connections are configured as:

| Subsystem | Signal Name | YD-ESP32-S3 Pin | Function | Notes |
| :--- | :--- | :--- | :--- | :--- |
| **QTR-8 Reflectance** | Sensor Pins 1-8 | GPIO 1, 2, 3, 4, 5, 6, 7, 14 | Analog inputs | Conflict-free ADC channels |
| **I2C Shared Bus** | SDA / SCL | GPIO 8 / GPIO 9 | Shared I2C | 400kHz Fast Mode |
| **VL53L0X ToF (Left)** | XSHUT_L | GPIO 35 | Digital output | Re-addresses to `0x30` |
| **VL53L0X ToF (Front)**| XSHUT_F | GPIO 36 | Digital output | Re-addresses to `0x31` |
| **VL53L0X ToF (Right)**| XSHUT_R | GPIO 37 | Digital output | Re-addresses to `0x32` |
| **TCS34725 RGB Color** | - | I2C (0x29) | Shared I2C | Address freed by XSHUT |
| **Buzzer Alert** | BUZZER | GPIO 38 | Digital output | Emits tones & whistles |
| **User Push Button** | BUTTON | GPIO 0 (Boot) | Digital input | Controls state transitions |
| **Status LEDs** | LED_R / G / B | GPIO 39 / 40 / 41 | Digital outputs | Color checkpoints & navigation states |

---

## 4. Operational Instructions

### Phase 1: Sweeping Calibration and Exploration
1. Place the robot at the starting cell `(0, 0)` facing **North** on the line.
2. Press the **Boot Button (GPIO 0)**.
3. The robot transitions to `STATE_CALIBRATE`, turning back and forth slowly for **4 seconds** to sweep the QTR-8 array over the line and record calibration limits.
4. The robot starts exploration (`STATE_EXPLORE`), lighting the LED **Blue**. It follows the line using PID.
5. Upon reaching a cell boundary (detected via PCNT encoder distance `1200` ticks or line intersections), the robot stops, scans the left, front, and right walls using the VL53L0X sensors, updates the internal grid map, computes the next cell direction using BFS Flood Fill, performs a pivot turn, and repeats.
6. If the TCS34725 color sensor confirms a **Red** or **Green** checkpoint band on the floor, it stops for **1 second**, lights up the respective LED color, and then resumes exploration.
7. Once the robot enters the center targets, it transitions to `STATE_FINISH`, stops, blasts the **Triple Referee Whistle** sequence (three 300ms 2.8kHz tones separated by 200ms silences), and goes to `STATE_IDLE`. The mapped ASCII maze is dumped over the Serial port.

### Phase 2: A* Speed Sprint
1. Pick up the robot and place it back at the starting cell `(0, 0)` facing **North**.
2. Press the **Boot Button (GPIO 0)**.
3. The robot reads the completed map from memory, calculates the optimal sprint path using A* pathfinding (with turn cost penalties to prefer straight runs), sets the PID gains to the aggressive Sprint profile, and enters `STATE_SPRINT` (indicated by a flashing Blue LED).
4. The robot follows the line at high speed, executing rapid 90-degree and 180-degree pivot turns at designated coordinates.
5. Upon reaching the center black finish square, it stops and emits the Triple Referee Whistle.

---

## 5. Serial Telemetry Parsing

To inspect the robot's real-time state, connect to the USB Serial port at **115200 baud**. Telemetry is printed at 5Hz as single-line flat JSON objects:

```json
{"t":15240,"state":"EXPLORE","x":2,"y":3,"heading":"NORTH","error":-45,"tof_f":120,"tof_l":250,"tof_r":245,"color":"NONE","mot_l":100,"mot_r":102}
```

*   `t`: System uptime in milliseconds.
*   `state`: Current state machine phase.
*   `x`, `y`: Discovered coordinate position in the grid.
*   `heading`: Absolute direction.
*   `error`: QTR-8 line error value.
*   `tof_f`, `tof_l`, `tof_r`: VL53L0X raw distances in mm.
*   `color`: Confirmed checkpoint color.
*   `mot_l`, `mot_r`: Power commands currently written to the motors.
