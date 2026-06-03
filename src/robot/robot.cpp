#include "robot.h"
#include "utils/telemetry.h"

Robot::Robot() 
    : floodFill(maze), 
      astar(maze), 
      currentState(STATE_IDLE), 
      previousState(STATE_IDLE), 
      currentCell{0, 0}, 
      currentHeading(DIR_NORTH), 
      isExplored(false), 
      pathIndex(0), 
      sharedDataMutex(nullptr), 
      calibrationCounter(0), 
      checkpointCounter(0), 
      finishBeeperCounter(0),
      latestLeftSpeed(0),
      latestRightSpeed(0) {
    memset(&sharedData, 0, sizeof(sharedData));
}

bool Robot::init() {
    Serial.println("[Robot] Commencing hardware initialization...");

    // Setup input button
    pinMode(PIN_BUTTON, INPUT_PULLUP);

    // Setup buzzer
    pinMode(PIN_BUZZER, OUTPUT);
    digitalWrite(PIN_BUZZER, LOW);

    // Setup color indicator LEDs
    pinMode(PIN_LED_RED, OUTPUT);
    pinMode(PIN_LED_GREEN, OUTPUT);
    pinMode(PIN_LED_BLUE, OUTPUT);
    digitalWrite(PIN_LED_RED, LOW);
    digitalWrite(PIN_LED_GREEN, LOW);
    digitalWrite(PIN_LED_BLUE, LOW);

    // Create FreeRTOS mutex for thread-safe cross-core sharing
    sharedDataMutex = xSemaphoreCreateMutex();
    if (sharedDataMutex == nullptr) {
        Serial.println("[Robot] Error: Failed to create SharedData Mutex.");
        return false;
    }

    // =============================================================================
    // STRICT CRITICAL I2C SEQUENCING
    // =============================================================================
    // 1. Initialize ToF sensors (reassigns default 0x29 addresses to 0x30/0x31/0x32)
    if (!tofSensors.init()) {
        Serial.println("[Robot] Critical Error: ToF Sensor subsystem failed to start.");
        return false;
    }

    // 2. Initialize TCS34725 Color Sensor (sits on I2C address 0x29)
    if (!colorSensor.init()) {
        Serial.println("[Robot] Critical Error: TCS34725 sensor failed to start.");
        return false;
    }

    // 3. Initialize Grove TB6612FNG Motor Driver (sits on I2C address 0x14)
    if (!motors.init()) {
        Serial.println("[Robot] Critical Error: Motor Driver subsystem failed to start.");
        return false;
    }

    // Initialize non-I2C sensors & actuators
    irArray.init();
    encoder.init();

    // Default configuration: 6x6 grid (Group Stage standard)
    maze.init(6, 6);

    // Automatically compute center target coordinates
    uint8_t w = maze.getWidth();
    uint8_t h = maze.getHeight();
    centerTargets.clear();
    if (w % 2 == 1) {
        centerTargets.push_back({static_cast<uint8_t>(w / 2), static_cast<uint8_t>(h / 2)});
    } else {
        centerTargets.push_back({static_cast<uint8_t>(w / 2 - 1), static_cast<uint8_t>(h / 2 - 1)});
        centerTargets.push_back({static_cast<uint8_t>(w / 2 - 1), static_cast<uint8_t>(h / 2)});
        centerTargets.push_back({static_cast<uint8_t>(w / 2), static_cast<uint8_t>(h / 2 - 1)});
        centerTargets.push_back({static_cast<uint8_t>(w / 2), static_cast<uint8_t>(h / 2)});
    }
    
    floodFill.setTargets(centerTargets);

    Serial.println("[Robot] Subsystems online. Robot is in STATE_IDLE.");
    return true;
}

void Robot::sensorTaskStep() {
    // 1. Gather IR reflectance values & calculate position
    int16_t lineErr = irArray.getLineError();
    bool isDead = irArray.isDeadEnd();
    bool leftBr = false, rightBr = false, straightBr = false;
    bool isIntersect = irArray.isIntersection(leftBr, rightBr, straightBr);

    // 2. Gather wall distances
    uint16_t fDist = 0, lDist = 0, rDist = 0;
    tofSensors.readDistances(fDist, lDist, rDist);
    bool fWall = (fDist < TOF_WALL_THRESHOLD_MM);
    bool lWall = (lDist < TOF_WALL_THRESHOLD_MM);
    bool rWall = (rDist < TOF_WALL_THRESHOLD_MM);

    // 3. Update color sensor filter
    CheckpointColor confirmedCol = colorSensor.update();

    // 4. Update the thread-shared data structure
    if (xSemaphoreTake(sharedDataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        sharedData.lineError = lineErr;
        sharedData.isDeadEnd = isDead;
        sharedData.leftBranch = leftBr;
        sharedData.rightBranch = rightBr;
        sharedData.straightBranch = straightBr;
        sharedData.isIntersection = isIntersect;

        sharedData.distFront = fDist;
        sharedData.distLeft = lDist;
        sharedData.distRight = rDist;
        sharedData.frontWall = fWall;
        sharedData.leftWall = lWall;
        sharedData.rightWall = rWall;

        sharedData.confirmedColor = confirmedCol;

        // Fetch state command from Core 1
        currentState = sharedData.robotState;

        xSemaphoreGive(sharedDataMutex);
    }

    // 5. Physical H/W color indication based on state and checkpoint
    if (confirmedCol == COLOR_RED) {
        digitalWrite(PIN_LED_RED, HIGH);
        digitalWrite(PIN_LED_GREEN, LOW);
        digitalWrite(PIN_LED_BLUE, LOW);
    } 
    else if (confirmedCol == COLOR_GREEN) {
        digitalWrite(PIN_LED_RED, LOW);
        digitalWrite(PIN_LED_GREEN, HIGH);
        digitalWrite(PIN_LED_BLUE, LOW);
    } 
    else {
        // No checkpoint band -> LEDs indicate navigation phases
        digitalWrite(PIN_LED_RED, LOW);
        digitalWrite(PIN_LED_GREEN, LOW);
        
        if (currentState == STATE_EXPLORE) {
            digitalWrite(PIN_LED_BLUE, HIGH); // Solid blue during exploration
        } 
        else if (currentState == STATE_SPRINT) {
            // Flash blue during A* speed run
            digitalWrite(PIN_LED_BLUE, (millis() % 200 < 100) ? HIGH : LOW);
        } 
        else {
            digitalWrite(PIN_LED_BLUE, LOW);
        }
    }
}

void Robot::navTaskStep() {
    SharedData localData;

    // Fetch latest sensor inputs from Core 0
    if (xSemaphoreTake(sharedDataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        localData = sharedData;
        xSemaphoreGive(sharedDataMutex);
    } else {
        // If mutex fails, skip step to keep 100Hz real-time frequency
        return;
    }

    // STATE MACHINE EXECUTION
    switch (currentState) {
        
        case STATE_IDLE:
            motors.stop();
            latestLeftSpeed = 0;
            latestRightSpeed = 0;
            break;

        case STATE_CALIBRATE:
            // Spin slowly in place to sweeps IR sensors over navigation line
            motors.drive(80, -80);
            latestLeftSpeed = 80;
            latestRightSpeed = -80;
            irArray.calibrateStep();
            
            calibrationCounter++;
            if (calibrationCounter >= 400) { // 4.0 seconds at 100Hz
                motors.stop();
                latestLeftSpeed = 0;
                latestRightSpeed = 0;
                delay(100);
                
                // Clear state, configure PID and jump straight to exploration
                pid.setProfile(PID_EXPLORE);
                encoder.reset();
                currentState = STATE_EXPLORE;
                currentCell = {0, 0};
                currentHeading = DIR_NORTH;
            }
            break;

        case STATE_EXPLORE: {
            // Check for color checkpoint band
            if (localData.confirmedColor == COLOR_RED || localData.confirmedColor == COLOR_GREEN) {
                previousState = STATE_EXPLORE;
                checkpointCounter = 0;
                motors.stop();
                latestLeftSpeed = 0;
                latestRightSpeed = 0;
                currentState = STATE_CHECKPOINT;
                break;
            }

            // Calculate standard PID speed correction based on error
            int16_t correction = pid.calculate(localData.lineError, 0.010f);
            int16_t base = pid.getBaseSpeed();
            motors.drive(base + correction, base - correction);
            latestLeftSpeed = base + correction;
            latestRightSpeed = base - correction;

            // Read distance accumulation
            int32_t leftTicks = encoder.getLeftCount();
            int32_t rightTicks = encoder.getRightCount();
            int32_t avgTicks = (abs(leftTicks) + abs(rightTicks)) / 2;

            // Cell boundary transition conditions:
            // 1. Traveled a full cell length (ENCODER_TICKS_PER_CELL)
            // 2. Hit an intersection line, and have traveled at least half a cell (prevents double triggers)
            if (avgTicks >= ENCODER_TICKS_PER_CELL || 
               (localData.isIntersection && avgTicks >= (ENCODER_TICKS_PER_CELL / 2))) {
                
                // Halt the robot to settle and take accurate ToF wall scan
                motors.stop();
                latestLeftSpeed = 0;
                latestRightSpeed = 0;
                delay(100);

                // Increment coordinates
                currentCell = maze.getNeighbor(currentCell, currentHeading);

                // Check if target goal coordinates are reached
                bool reachedGoal = false;
                for (const auto& target : centerTargets) {
                    if (currentCell == target) {
                        reachedGoal = true;
                        break;
                    }
                }

                if (reachedGoal) {
                    isExplored = true;
                    currentState = STATE_FINISH;
                    break;
                }

                // Resolve absolute directions of current cell walls
                Direction leftAbs  = static_cast<Direction>((static_cast<int>(currentHeading) + 3) % 4);
                Direction rightAbs = static_cast<Direction>((static_cast<int>(currentHeading) + 1) % 4);
                Direction frontAbs = currentHeading;

                // Update wall configurations in our shared maze map
                maze.setWall(currentCell.x, currentCell.y, frontAbs, localData.frontWall);
                maze.setWall(currentCell.x, currentCell.y, leftAbs, localData.leftWall);
                maze.setWall(currentCell.x, currentCell.y, rightAbs, localData.rightWall);
                
                // Backtracking wall is always open since we came from there
                Direction backAbs = getOppositeDirection(currentHeading);
                maze.setWall(currentCell.x, currentCell.y, backAbs, false);

                // Recompute Flood Fill distance matrix
                floodFill.compute();

                // Obtain the next heading direction
                Direction nextHeading = floodFill.getNextDirection(currentCell, currentHeading);

                // Execute mechanical pivot if required
                if (nextHeading != currentHeading) {
                    executePivotTurn(nextHeading);
                }

                // Reset encoder baseline for the next cell
                encoder.reset();
            }
            break;
        }

        case STATE_CHECKPOINT:
            motors.stop();
            latestLeftSpeed = 0;
            latestRightSpeed = 0;
            checkpointCounter++;
            if (checkpointCounter >= 100) { // 1.0 seconds at 100Hz
                // Resume previous navigation task
                currentState = previousState;
                encoder.reset(); // Prevent overflow or false distance jumps
            }
            break;

        case STATE_SPRINT: {
            // Check for color checkpoint band
            if (localData.confirmedColor == COLOR_RED || localData.confirmedColor == COLOR_GREEN) {
                previousState = STATE_SPRINT;
                checkpointCounter = 0;
                motors.stop();
                latestLeftSpeed = 0;
                latestRightSpeed = 0;
                currentState = STATE_CHECKPOINT;
                break;
            }

            // Run speed-run aggressive PID
            int16_t correction = pid.calculate(localData.lineError, 0.010f);
            int16_t base = pid.getBaseSpeed();
            motors.drive(base + correction, base - correction);
            latestLeftSpeed = base + correction;
            latestRightSpeed = base - correction;

            int32_t leftTicks = encoder.getLeftCount();
            int32_t rightTicks = encoder.getRightCount();
            int32_t avgTicks = (abs(leftTicks) + abs(rightTicks)) / 2;

            // Path step transition check
            if (avgTicks >= ENCODER_TICKS_PER_CELL || 
               (localData.isIntersection && avgTicks >= (ENCODER_TICKS_PER_CELL / 2))) {
                
                motors.stop();
                latestLeftSpeed = 0;
                latestRightSpeed = 0;
                delay(100);

                pathIndex++;
                if (pathIndex >= sprintPath.cells.size()) {
                    currentState = STATE_FINISH;
                    break;
                }

                currentCell = sprintPath.cells[pathIndex];

                // If another cell remains on the A* track, check for turns
                if (pathIndex + 1 < sprintPath.cells.size()) {
                    Coordinate nextCell = sprintPath.cells[pathIndex + 1];
                    Direction nextHeading = getDirection(currentCell, nextCell);

                    if (nextHeading != currentHeading) {
                        executePivotTurn(nextHeading);
                    }
                }

                encoder.reset();
            }
            break;
        }

        case STATE_FINISH:
            motors.stop();
            latestLeftSpeed = 0;
            latestRightSpeed = 0;
            // Sound referee whistle beep pattern
            handleFinalWhistle();
            currentState = STATE_IDLE;
            break;
    }

    // Write internal states back to shared data struct for Core 0 to see
    if (xSemaphoreTake(sharedDataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        sharedData.robotState = currentState;
        sharedData.currentCell = currentCell;
        sharedData.currentHeading = currentHeading;
        xSemaphoreGive(sharedDataMutex);
    }

    // 5Hz Telemetry Logging (runs every 200ms)
    static uint32_t lastTelemetryTime = 0;
    if (millis() - lastTelemetryTime >= 200) {
        lastTelemetryTime = millis();
        TelemetryLogger::send(
            millis(),
            currentState,
            currentCell,
            currentHeading,
            localData.lineError,
            localData.distFront,
            localData.distLeft,
            localData.distRight,
            localData.confirmedColor,
            latestLeftSpeed,
            latestRightSpeed
        );
        
        static bool lastExplored = false;
        if (isExplored && !lastExplored) {
            lastExplored = true;
            TelemetryLogger::printMazeMap(maze);
        }
    }
}

void Robot::executePivotTurn(Direction targetDir) {
    if (targetDir == currentHeading) return;

    // Calculate clockwise relative turning offset
    int diff = (static_cast<int>(targetDir) - static_cast<int>(currentHeading) + 4) % 4;

    int32_t targetTicks = 0;
    int16_t speedL = 0;
    int16_t speedR = 0;

    if (diff == 1) {
        // 90 degrees Right
        targetTicks = ENCODER_TICKS_90_DEG;
        speedL = 100;
        speedR = -100;
    } 
    else if (diff == 3) {
        // 90 degrees Left
        targetTicks = ENCODER_TICKS_90_DEG;
        speedL = -100;
        speedR = 100;
    } 
    else if (diff == 2) {
        // 180 degrees U-Turn
        targetTicks = ENCODER_TICKS_90_DEG * 2;
        speedL = 100;
        speedR = -100;
    } 
    else {
        return; // No rotation needed
    }

    motors.stop();
    delay(100);
    encoder.reset();

    // Pivot rotation loop
    while (true) {
        int32_t leftCount = abs(encoder.getLeftCount());
        int32_t rightCount = abs(encoder.getRightCount());
        int32_t avg = (leftCount + rightCount) / 2;

        if (avg >= targetTicks) {
            break;
        }

        motors.drive(speedL, speedR);
        latestLeftSpeed = speedL;
        latestRightSpeed = speedR;
        vTaskDelay(pdMS_TO_TICKS(5)); // Feed FreeRTOS watchdog
    }

    motors.stop();
    latestLeftSpeed = 0;
    latestRightSpeed = 0;
    delay(100);
    currentHeading = targetDir;
}

bool Robot::isButtonPressed() const {
    return (digitalRead(PIN_BUTTON) == LOW);
}

void Robot::handleButtonPress() {
    delay(50); // Debounce delay
    if (digitalRead(PIN_BUTTON) != LOW) return;

    if (currentState == STATE_IDLE) {
        if (isExplored) {
            // Phase 2: A* Speed Run
            Serial.println("[Robot] Button Pressed! Generating A* Speed-Run Path...");
            sprintPath = astar.search({0, 0}, DIR_NORTH, centerTargets);

            if (!sprintPath.cells.empty()) {
                Serial.print("[Robot] A* Path calculated. Cost: ");
                Serial.println(sprintPath.cost);
                
                pathIndex = 0;
                currentCell = {0, 0};
                currentHeading = DIR_NORTH;
                pid.setProfile(PID_SPRINT);
                
                // Clear encoders and enter sprint
                encoder.reset();
                currentState = STATE_SPRINT;
            } else {
                Serial.println("[Robot] Error: A* failed to find path. Re-exploring.");
                isExplored = false;
                beepBuzzer(1000, 500); // Error sound
            }
        } 
        else {
            // Phase 1: Exploration
            Serial.println("[Robot] Button Pressed! Starting Exploration...");
            // Initialize fresh maze
            maze.init(6, 6); 
            currentCell = {0, 0};
            currentHeading = DIR_NORTH;
            
            // Re-apply center goals
            uint8_t w = maze.getWidth();
            uint8_t h = maze.getHeight();
            centerTargets.clear();
            if (w % 2 == 1) {
                centerTargets.push_back({static_cast<uint8_t>(w / 2), static_cast<uint8_t>(h / 2)});
            } else {
                centerTargets.push_back({static_cast<uint8_t>(w / 2 - 1), static_cast<uint8_t>(h / 2 - 1)});
                centerTargets.push_back({static_cast<uint8_t>(w / 2 - 1), static_cast<uint8_t>(h / 2)});
                centerTargets.push_back({static_cast<uint8_t>(w / 2), static_cast<uint8_t>(h / 2 - 1)});
                centerTargets.push_back({static_cast<uint8_t>(w / 2), static_cast<uint8_t>(h / 2)});
            }
            floodFill.setTargets(centerTargets);

            calibrationCounter = 0;
            currentState = STATE_CALIBRATE;
        }
    } 
    else {
        // Emergency Stop if button is pressed during run
        Serial.println("[Robot] Emergency Stop Triggered!");
        motors.stop();
        latestLeftSpeed = 0;
        latestRightSpeed = 0;
        currentState = STATE_IDLE;
        beepBuzzer(800, 100);
        delay(100);
        beepBuzzer(800, 100);
    }

    // Write command back to shared data structure
    if (xSemaphoreTake(sharedDataMutex, pdMS_TO_TICKS(5)) == pdTRUE) {
        sharedData.robotState = currentState;
        sharedData.currentCell = currentCell;
        sharedData.currentHeading = currentHeading;
        xSemaphoreGive(sharedDataMutex);
    }
}

void Robot::beepBuzzer(uint32_t frequency, uint32_t durationMs) {
    // Generate square wave on buzzer pin
    tone(PIN_BUZZER, frequency, durationMs);
    delay(durationMs);
    noTone(PIN_BUZZER);
}

void Robot::handleFinalWhistle() {
    Serial.println("[Robot] Final whistle! Match over.");
    for (int i = 0; i < 3; ++i) {
        // High frequency referee tone (2.8kHz) for 300ms
        tone(PIN_BUZZER, 2800);
        delay(300);
        noTone(PIN_BUZZER);
        if (i < 2) {
            delay(200); // 200ms silence between whistle blasts
        }
    }
}
