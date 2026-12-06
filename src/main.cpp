#include <Arduino.h>
#include <HX711.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <ESP32Servo.h>
#include <AccelStepper.h>
#include <Preferences.h>

void sortPelletToBin(uint8_t targetBin); 
void homeBinStepper();
void moveToNextHole();
void loadState();
void saveState();
void markCleanShutdown();



// Pin Definitions
#define LOADCELL_DOUT_PIN 16
#define LOADCELL_SCK_PIN 17
#define START_SWITCH_PIN 23
#define STEPPER_STEP_PIN 26
#define STEPPER_DIR_PIN 25
#define STEPPER_EN_PIN 33
#define POSITION_SENSOR_PIN 34
#define BIN_STEPPER_STEP_PIN 14
#define BIN_STEPPER_DIR_PIN 27
#define BIN_STEPPER_EN_PIN 32
#define BIN_SENSOR_PIN 4
#define KNOCKER_SERVO_PIN 18
#define I2C_SDA 21
#define I2C_SCL 22



// Constants
#define DISPLAY_ROTATION_INTERVAL 3000
#define CALIBRATION_SAMPLES 20
#define MAX_DISPENSE_ATTEMPTS 40
#define MIN_VALID_WEIGHT (0.1 * 15.4324)  // Convert to grains
#define TOLERANCE 0.006        // 0.6% tolerance for target bin
#define OUTER_TOLERANCE 0.015  // 1.5% tolerance for outer bins
#define SETTLE_TIME 1800       // ms for scale to settle after pellet drop
#define WEIGHT_SAMPLES 25      // HX711 samples per get_units() call (more = less noise)
#define NUM_MEASURE_READINGS 5 // number of averaged readings for final weight
#define MEASURE_INTERVAL 250   // ms between each of the NUM_MEASURE_READINGS
#define MEASURE_TIMEOUT 5000  // max ms in measure phase before forcing result
#define DEBOUNCE_TIME 250
#define KNOCKER_REST 10
#define KNOCKER_STRIKE 70
#define NUM_BINS 6
#define BIN_ANGLE 38
#define STEPS_PER_REV 400



// Calculate steps per bin
const float STEPS_PER_BIN = (STEPS_PER_REV) * (BIN_ANGLE / 360.0);


// System States
enum SystemState {
    STOPPED,
    RUNNING,
    PAUSED
};

enum ProcessState {
    CALIBRATING,
    READY,
    WAITING_FOR_WEIGHT,
    SORTING
};

// Structures
struct WeightReading {
    unsigned long startTime;
    bool settling;
    bool completed;
    float preWeight;
    uint8_t measureCount;      // number of post-weight readings taken
    float measureSum;          // sum of post-weight readings for averaging
    unsigned long lastMeasureTime;
};

struct BinStats {
    uint32_t count;
    float totalWeight;
    float averageWeight;  // New field for average weight
    const char* label;
};

// Add these structures for saving/loading state
struct SavedState {
    float targetWeight;
    uint32_t binCounts[NUM_BINS];
    float binTotalWeights[NUM_BINS];
    uint32_t totalPellets;
    bool cleanShutdown;
};

// Add near other structures
struct CalibrationSample {
    float weight;
    bool used;  // Flag to mark if sample is used in final calculation
};

// Add with other global variables
CalibrationSample calibrationLog[CALIBRATION_SAMPLES];

// Global Variables
SystemState systemState = STOPPED;
ProcessState processState = READY;  // Default to READY, will be updated in loadState()
WeightReading weightReading = {0, false, false, 0, 0, 0.0f, 0};
int dispenseAttempts = 0;
int calCount = 0;
float calibrationTotal = 0.0;
float TARGET_WEIGHT = 0;  // Initial target in grains
bool needsSort = false;
uint8_t targetBin = 2;
unsigned long lastDisplayUpdate = 0;
uint8_t currentDisplayPage = 1;
uint32_t totalPellets = 0;
unsigned long lastSwitchTime = 0;
bool binEmpty = false;
float lastMeasuredWeight = 0.0; // Add lastMeasuredWeight
bool calibrationDone = false;  // New variable to track calibration status
bool showingTotals = false;
unsigned long lastStatsSwitch = 0;
#define STATS_SWITCH_INTERVAL 5000  // 5 seconds


// Now place analyzeCalibrationSamples() here
void analyzeCalibrationSamples() {
    float sum = 0;
    float mean = 0;
    int validCount = 0;
    
    // First pass: calculate initial mean
    for(int i = 0; i < CALIBRATION_SAMPLES; i++) {
        sum += calibrationLog[i].weight;
        calibrationLog[i].used = true;
    }
    mean = sum / CALIBRATION_SAMPLES;
    
    // Mark outliers as unused
    for(int i = 0; i < CALIBRATION_SAMPLES; i++) {
        if(calibrationLog[i].weight > mean * 1.7) {
            calibrationLog[i].used = false;
            Serial.printf("Sample %d (%.3f gr) marked as outlier\n", 
                        i, calibrationLog[i].weight);
        }
    }
    
    // Recalculate mean with valid samples only
    sum = 0;
    validCount = 0;
    for(int i = 0; i < CALIBRATION_SAMPLES; i++) {
        if(calibrationLog[i].used) {
            sum += calibrationLog[i].weight;
            validCount++;
        }
    }
    
    if(validCount > 0) {
        TARGET_WEIGHT = sum / validCount;
        Serial.printf("Final target weight: %.3f gr (from %d valid samples)\n", 
                     TARGET_WEIGHT, validCount);
    } else {
        Serial.println("Error: No valid calibration samples!");
        // Handle error condition
    }
}

// Initialize objects
HX711 scale;
LiquidCrystal_I2C lcd(0x27, 20, 4);
Servo knockerServo;
AccelStepper stepper(AccelStepper::DRIVER, STEPPER_STEP_PIN, STEPPER_DIR_PIN);
// Stepper motor object for the bin sorter
AccelStepper binStepper(AccelStepper::DRIVER, BIN_STEPPER_STEP_PIN, BIN_STEPPER_DIR_PIN);

// Bin statistics initialization
BinStats bins[6] = {
    {0, 0.0, 0.0, "VLight"},
    {0, 0.0, 0.0, "Light "},
    {0, 0.0, 0.0, "Target"},
    {0, 0.0, 0.0, "Heavy "},
    {0, 0.0, 0.0, "VHeavy"},
    {0, 0.0, 0.0, "Calib "}
};

Preferences preferences;
RTC_DATA_ATTR bool wasRunning = false;  // Stored in RTC memory

const char* getProcessStateMessage(ProcessState s) {
    switch (s) {
        case CALIBRATING: return "CALIBRATING";
        case READY: return "Dispensing";
        case WAITING_FOR_WEIGHT: return "WEIGHING";
        case SORTING: return "SORTING";
        default: return "";
    }
}

const char* getStatusMessage() {
    if (systemState != RUNNING) {
        return systemState == STOPPED ? "STOPPED" : "PAUSED";
    }
    return getProcessStateMessage(processState);
}

// Debug helper: print a scale reading in grams and grains
void printScaleReading(const char* label, float grams, int samples = 0) {
    if (samples > 0) {
        Serial.printf("[SCALE] %s: %.4f g | %.3f gr  (avg of %d)\n",
                      label, grams, grams * 15.4324f, samples);
    } else {
        Serial.printf("[SCALE] %s: %.4f g | %.3f gr\n",
                      label, grams, grams * 15.4324f);
    }
}

float readScaleDebug(const char* label, int samples = WEIGHT_SAMPLES) {
    float grams = scale.get_units(samples);
    printScaleReading(label, grams, samples);
    return grams;
}

void setup() {
    Serial.begin(115200);
    
    // Initialize pins
    pinMode(START_SWITCH_PIN, INPUT_PULLUP);
    pinMode(POSITION_SENSOR_PIN, INPUT_PULLDOWN);
    pinMode(STEPPER_STEP_PIN, OUTPUT);
    pinMode(STEPPER_DIR_PIN, OUTPUT);
    pinMode(STEPPER_EN_PIN, OUTPUT);
    pinMode(BIN_STEPPER_STEP_PIN, OUTPUT);
    pinMode(BIN_STEPPER_DIR_PIN, OUTPUT);
    pinMode(BIN_STEPPER_EN_PIN, OUTPUT);
    
    // Initialize I2C and LCD
    Wire.begin(I2C_SDA, I2C_SCL);
    lcd.init();
    lcd.backlight();
    
    // Show startup screen and record start time
    unsigned long startTime = millis();  // Record when we start
    
    lcd.clear();
    lcd.setCursor(4, 0);  // Center on first line
    lcd.print("Automatic");
    lcd.setCursor(2, 1);  // Center on second line
    lcd.print("Pellet Weigher");
    lcd.setCursor(8, 2);  // Center on third line
    lcd.print("by");
    lcd.setCursor(2, 3);  // Center on fourth line
    lcd.print("Izzy Edmunds");
    
    // Continue with initialization while screen is showing
    ESP32PWM::allocateTimer(0);
    ESP32PWM::allocateTimer(1);
    knockerServo.attach(KNOCKER_SERVO_PIN);

    // Initialize scale with calibration values
    scale.begin(LOADCELL_DOUT_PIN, LOADCELL_SCK_PIN);
    scale.set_offset(3809484);
    scale.set_scale(31524.972656);
    
    // Initialize stepper motor with working values
    stepper.setMaxSpeed(60);
    stepper.setAcceleration(1500);
    digitalWrite(STEPPER_EN_PIN, LOW);

    // Initialize bin stepper motor
    binStepper.setMaxSpeed(3000);
    binStepper.setAcceleration(3000);
    pinMode(BIN_STEPPER_EN_PIN, OUTPUT);
    digitalWrite(BIN_STEPPER_EN_PIN, LOW); // Enable the stepper
    pinMode(BIN_SENSOR_PIN, INPUT_PULLUP);

    Serial.println("Starting homing ...");
    homeBinStepper();
    Serial.println("Homing complete.");

    // Set initial positions
    knockerServo.write(KNOCKER_REST);
    
    // Clear the scale with knocker at startup
    delay(100);  // Wait for servo to initialize
    knockerServo.write(KNOCKER_STRIKE);
    delay(200);
    knockerServo.write(KNOCKER_REST);
    //delay(200);
    
    moveToNextHole();
    delay(500);
    knockerServo.write(KNOCKER_STRIKE);
    delay(200);
    knockerServo.write(KNOCKER_REST);
    
    // Calculate how long we've been running and wait remaining time
    unsigned long elapsedTime = millis() - startTime;
    if (elapsedTime < 10000) {
        delay(10000 - elapsedTime);
    }
    
    // After 20 seconds, show the "Press START" message
    lcd.clear();
    lcd.setCursor(0, 0);
    lcd.print("Press START");
    lcd.setCursor(0, 1);
    lcd.print("to begin...");

    loadState();  // Load state after hardware init
}


void homeBinStepper() {
  Serial.println("Starting homeBinStepper()");
  digitalWrite(BIN_STEPPER_EN_PIN, LOW); // Ensure enabled
  delay(10);

  int initialSensorState = digitalRead(BIN_SENSOR_PIN);
  Serial.print("Initial Sensor State: ");
  Serial.println(initialSensorState);

  int homingDirection = LOW;
  if (initialSensorState == 0) {
    Serial.println("Sensor already triggered, reversing direction");
    homingDirection = HIGH;
  }
  digitalWrite(BIN_STEPPER_DIR_PIN, homingDirection);
  Serial.print("Homing Direction: ");
  Serial.println(homingDirection);

  binStepper.setMaxSpeed(500);
  binStepper.setSpeed(homingDirection == LOW ? -500 : 500); // Set initial speed based on direction

  Serial.println("Starting homing loop:");
  while (digitalRead(BIN_SENSOR_PIN) == initialSensorState) {
    binStepper.runSpeed();
    //Serial.print("Sensor Reading in loop: ");
    //Serial.println(digitalRead(BIN_SENSOR_PIN));
  }
  Serial.println("Homing Loop Complete, sensor changed state");
  //delay(500);
  Serial.print("Final Sensor State: ");
  Serial.println(digitalRead(BIN_SENSOR_PIN));

  // Corrected back-off direction setting:
  digitalWrite(BIN_STEPPER_DIR_PIN, !homingDirection); // Reverse direction for back-off
  binStepper.setSpeed(homingDirection == LOW ? 500 : -500); // Set back-off speed
  for (int i = 0; i < 50; i++) {
    binStepper.runSpeed();
    delay(2);
  }

  binStepper.setCurrentPosition(2 * STEPS_PER_BIN);
  digitalWrite(BIN_STEPPER_EN_PIN, LOW);
  Serial.println("Bin stepper homed.");

  // Move to bin 5
  sortPelletToBin(5);
}

void sortPelletToBin(uint8_t targetBin) {
  if (targetBin >= NUM_BINS) {
    Serial.println("Invalid target bin!");
    return;
  }
    digitalWrite(BIN_STEPPER_EN_PIN, LOW);
  long targetPosition = targetBin * STEPS_PER_BIN;
  binStepper.moveTo(targetPosition);

  while (binStepper.distanceToGo() != 0) {
    binStepper.run();
  }
    digitalWrite(BIN_STEPPER_EN_PIN, LOW);
}

void moveToNextHole() {
    Serial.println("[SCALE] --- moveToNextHole ---");
    weightReading.preWeight = readScaleDebug("pre-weight BEFORE dispense move");
    
    stepper.setMaxSpeed(70);
    // Move until sensor detected
    while (digitalRead(POSITION_SENSOR_PIN) == LOW) {
        stepper.move(1);
        stepper.run();
    }
    
    // Move 40 steps to align hole
    stepper.move(40);
    while (stepper.distanceToGo() != 0) {
        stepper.run();
    }
    
    // Do the wiggle
    stepper.setMaxSpeed(2800);
    for (int i = 0; i < 4; i++) {
        stepper.move(-3);
        while (stepper.distanceToGo() != 0) {
            stepper.run();
        }
        stepper.move(3);
        while (stepper.distanceToGo() != 0) {
            stepper.run();
        }
    }
    stepper.setMaxSpeed(70);

    // Snapshot after mechanical motion (pan should still be empty / pre-pellet)
    readScaleDebug("after dispense move+wiggle (empty check)");
}

void updateDisplay() {
    if (binEmpty) {
        // Don't update anything if bin is empty
        return;
    }
    lcd.clear();
    lcd.setCursor(0, 0);
    
    switch(currentDisplayPage) {
        case 0:
            lcd.printf("Running Tot:%d", totalPellets);
            lcd.setCursor(0, 1);
            lcd.printf("Target: %.3f gr", TARGET_WEIGHT);  // Show in grains
            lcd.setCursor(0, 2);
            lcd.printf("bin%d weight %.3fgr", targetBin, lastMeasuredWeight); 
            break;
            
        /*case 1:
            lcd.print("Bin Averages (gr):");
            lcd.setCursor(0, 1);
            // Show averages for first 3 bins (VL, L, T)
            lcd.printf("VL:%.2f L:%.2f", 
                      bins[0].count > 0 ? bins[0].totalWeight / bins[0].count : 0.0,
                      bins[1].count > 0 ? bins[1].totalWeight / bins[1].count : 0.0);
            lcd.setCursor(0, 2);
            // Show averages for next 2 bins (H, VH)
            lcd.printf("T:%.2f H:%.2f", 
                      bins[2].count > 0 ? bins[2].totalWeight / bins[2].count : 0.0,
                      bins[3].count > 0 ? bins[3].totalWeight / bins[3].count : 0.0);
            lcd.setCursor(0, 3);
            lcd.printf("VH:%.2f", 
                      bins[4].count > 0 ? bins[4].totalWeight / bins[4].count : 0.0);
            break;*/

            case 1:  // Statistics display with cycling
            if (!showingTotals) {
                // Show averages (original display)
                lcd.print("Bin Averages (gr):");
                lcd.setCursor(0, 1);
                lcd.printf("VL:%.2f L:%.2f", 
                          bins[0].count > 0 ? bins[0].totalWeight / bins[0].count : 0.0,
                          bins[1].count > 0 ? bins[1].totalWeight / bins[1].count : 0.0);
                lcd.setCursor(0, 2);
                lcd.printf("T:%.2f H:%.2f", 
                          bins[2].count > 0 ? bins[2].totalWeight / bins[2].count : 0.0,
                          bins[3].count > 0 ? bins[3].totalWeight / bins[3].count : 0.0);
                lcd.setCursor(0, 3);
                lcd.printf("VH:%.2f", 
                          bins[4].count > 0 ? bins[4].totalWeight / bins[4].count : 0.0);
            } else {
                // Show totals
                lcd.print("Bin Totals:");
                lcd.setCursor(0, 1);
                lcd.printf("VL:%d L:%d", bins[0].count, bins[1].count);
                lcd.setCursor(0, 2);
                lcd.printf("T:%d H:%d", bins[2].count, bins[3].count);
                lcd.setCursor(0, 3);
                lcd.printf("VH:%d Cal:%d", bins[4].count, bins[5].count);
            }
            break;
            
        case 2:
            lcd.printf("Calibration: %d/%d", calCount, CALIBRATION_SAMPLES);
            lcd.setCursor(0, 1);
            lcd.printf("Weight: %.3f gr", lastMeasuredWeight);
            lcd.setCursor(0, 2);
            if(calCount > 0) {
                float lastWeight = calibrationLog[calCount-1].weight;
                lcd.printf("Last: %.3f gr", lastWeight);
            }
            break;
    }
    
    // Only show status line for pages 0 and 2
    if (currentDisplayPage != 1) {
        lcd.setCursor(0, 3);
        lcd.printf("Status: %s", getStatusMessage());
    }
}

void startNewReading() {
    weightReading.startTime = millis();
    weightReading.settling = true;
    weightReading.completed = false;
    weightReading.measureCount = 0;
    weightReading.measureSum = 0.0f;
    weightReading.lastMeasureTime = 0;
    Serial.printf("[SCALE] Settle start (%d ms). Locked pre-weight baseline: %.4f g | %.3f gr\n",
                  SETTLE_TIME, weightReading.preWeight, weightReading.preWeight * 15.4324f);
}

void handleCalibrationWeight(float weightGrains) {
    Serial.printf("Entered handleCalibrationWeight with weight: %.3f\n", weightGrains);
    
    // Store weight in calibration log
    calibrationLog[calCount].weight = weightGrains;
    
    bins[5].count++;
    bins[5].totalWeight += weightGrains;
    dispenseAttempts = 0;
    
    targetBin = 5;
    needsSort = true;
    
    calCount++;
    
    if (calCount >= CALIBRATION_SAMPLES) {
        analyzeCalibrationSamples();  // Analyze all samples
        processState = SORTING;
        currentDisplayPage = 0;
        
        // Display calibration results
        lcd.clear();
        lcd.setCursor(0, 0);
        lcd.print("Calibration Done");
        lcd.setCursor(0, 1);
        lcd.printf("Target: %.3f gr", TARGET_WEIGHT);
        delay(2000);
        
        // Set calibration done flag
        calibrationDone = true;  // Mark calibration as done
        
        // Save the calibration state
        saveState();  // Save the state after calibration is done
    } else {
        processState = SORTING;
    }
}

void handleNormalWeight(float weightGrains) {
    // Check for double pellets first
    if (weightGrains > TARGET_WEIGHT * 1.7) {
        targetBin = 5;  // Send to calibration bin
        bins[targetBin].count++;
        bins[targetBin].totalWeight += weightGrains;
        needsSort = true;
        processState = SORTING;
        return;
    }
    
    // Normal single pellet handling continues...
    float deviation = (weightGrains - TARGET_WEIGHT) / TARGET_WEIGHT;
    
    if (deviation < -OUTER_TOLERANCE * 2) targetBin = 0;  // Very Light
    else if (deviation < -TOLERANCE) targetBin = 1;       // Light
    else if (deviation <= TOLERANCE) targetBin = 2;       // Target
    else if (deviation <= OUTER_TOLERANCE * 2) targetBin = 3;  // Heavy
    else targetBin = 4;                                   // Very Heavy
    
    bins[targetBin].count++;
    bins[targetBin].totalWeight += weightGrains;
    totalPellets++;
    dispenseAttempts = 0;
    
    Serial.printf("Weight: %.3f gr, Bin: %d (dev: %.3f%%)\n", 
                 weightGrains, targetBin, deviation * 100);
    
    needsSort = true;
    processState = SORTING;
}

void handleSwitches() {
    static unsigned long pressStartTime = 0;
    bool startPressed = !digitalRead(START_SWITCH_PIN);

    if (millis() - lastSwitchTime < DEBOUNCE_TIME) return;

    if (startPressed) {
        if (pressStartTime == 0) {
            pressStartTime = millis();
        }
        
        // Check for long press (5 seconds instead of 3)
        if (millis() - pressStartTime > 5000) {  // Changed from 3000 to 5000
            // Handle shutdown
            systemState = STOPPED;
            lcd.clear();
            lcd.setCursor(0, 0);
            lcd.print("Safe to power off");
            lcd.setCursor(0, 1);  // Move to the next line
            lcd.print("Total Pellets:");  // Display label on the first line
            lcd.setCursor(0, 2);  // Move to the next line for the number
            lcd.printf("%d", totalPellets);  // Display total pellets weighed on the second line
            markCleanShutdown();
            while(true) { delay(100); }  // Wait for power off
        }
    } else {
        if (pressStartTime > 0) {
            // Normal button press handling
            if (millis() - pressStartTime < 5000) {  // Changed from 3000 to 5000
                lastSwitchTime = millis();
                
                if (binEmpty) {
                    // When bin was empty, only allow transition to RUNNING
                    systemState = RUNNING;
                    binEmpty = false;
                    currentDisplayPage = 0;  // Set to case 0 display when starting
                    Serial.println("System Started");
                } else {
                    // Toggle between RUNNING and PAUSED
                    if (systemState == RUNNING) {
                        systemState = PAUSED;
                        currentDisplayPage = 1;  // Show statistics when paused
                        showingTotals = false;   // Start with averages view
                        lastStatsSwitch = millis();  // Initialize the display cycle timer
                        Serial.println("System Paused");
                    } else if (systemState == PAUSED || systemState == STOPPED) {
                        systemState = RUNNING;
                        currentDisplayPage = 0;  // Reset to page 0 when unpausing
                        if (processState == CALIBRATING) {
                            calCount = 0;
                            calibrationTotal = 0;
                            scale.tare();
                            lcd.clear();
                            lcd.print("Tare complete");
                            delay(2000);
                            Serial.println("Starting calibration sequence");
                        }
                        Serial.println("System Started");
                    }
                }
                updateDisplay();
            }
            pressStartTime = 0;
        }
    }
}

void saveState() {
    preferences.begin("pelletsorter", false);
    
    // Save critical data
    preferences.putFloat("targetWeight", TARGET_WEIGHT);
    preferences.putUInt("totalPellets", totalPellets);
    preferences.putBool("cleanShutdown", false);  // Mark as dirty
    preferences.putBool("calibrationDone", calibrationDone);  // Save calibration status
    preferences.putBool("wasRunning", true);  // In saveState()
    preferences.putInt("calCount", calCount);

    // Save bin statistics
    for (int i = 0; i < NUM_BINS; i++) {
        char countKey[8], weightKey[8];
        sprintf(countKey, "count%d", i);
        sprintf(weightKey, "weight%d", i);
        preferences.putUInt(countKey, bins[i].count);
        preferences.putFloat(weightKey, bins[i].totalWeight);
    }
    
    preferences.end();
    wasRunning = true;  // Set RTC flag
}

void loadState() {
    preferences.begin("pelletsorter", true);
    
    bool cleanShutdown = preferences.getBool("cleanShutdown", true);
    bool wasRunningPref = preferences.getBool("wasRunning", false);
    
    // Only recover state if it was an unclean shutdown while running
    if (!cleanShutdown && wasRunningPref) {
        TARGET_WEIGHT = preferences.getFloat("targetWeight", 0);
        calibrationDone = preferences.getBool("calibrationDone", false);
        totalPellets = preferences.getUInt("totalPellets", 0);
        
        for (int i = 0; i < NUM_BINS; i++) {
            char countKey[8], weightKey[8];
            sprintf(countKey, "count%d", i);
            sprintf(weightKey, "weight%d", i);
            bins[i].count = preferences.getUInt(countKey, 0);
            bins[i].totalWeight = preferences.getFloat(weightKey, 0.0);
        }

        calCount = CALIBRATION_SAMPLES;
        processState = READY;
        systemState = RUNNING;
    }
    
    preferences.end();
}

void markCleanShutdown() {
    preferences.begin("pelletsorter", false);
    preferences.putBool("cleanShutdown", true);
    preferences.putBool("wasRunning", false);  // Clear wasRunning flag on clean shutdown
    preferences.end();
}

void loop() {
    binStepper.run();//Essential for AccelStepper!
    stepper.run();  // Essential for stepper operation

    static ProcessState lastState = processState;
    if (lastState != processState) {
        Serial.printf("State changed from %s to %s\n",
            getProcessStateMessage(lastState), getStatusMessage());
        lastState = processState;
        updateDisplay();
    }

    handleSwitches();

     // Add regular display updates when in stats mode
    if (currentDisplayPage == 1 && systemState == PAUSED) {
        if (millis() - lastStatsSwitch >= STATS_SWITCH_INTERVAL) {
            showingTotals = !showingTotals;
            lastStatsSwitch = millis();
            updateDisplay();  // Force display update when switching
        }
    }

    if (systemState != RUNNING) {
        if (systemState == STOPPED && !binEmpty) {  // Only show "Press START" if not empty
            lcd.clear();
            lcd.setCursor(0, 0);
            lcd.print("Press START");
            lcd.setCursor(0, 1);
            lcd.print("to begin...");
        }
        delay(100);
        return; // Exits the loop immediately
    }

    switch (processState) {
        case CALIBRATING:
            Serial.println("CALIBRATING"); // Debug output
            Serial.print("currentDisplayPage before CALIBRATING case: ");
            Serial.println(currentDisplayPage);
            currentDisplayPage = 2; // Set display page to 2 for calibration info
            updateDisplay(); // Update display after setting the page
            Serial.print("currentDisplayPage after setting to 2: ");
            Serial.println(currentDisplayPage);
            if (calCount >= CALIBRATION_SAMPLES) {
                Serial.println("Calibration samples complete, moving to READY");
                processState = READY;
                currentDisplayPage = 0; // Reset display page to 0
                updateDisplay();
                break;
            }
            Serial.printf("Starting calibration sample %d\n", calCount + 1);
            moveToNextHole();
            startNewReading();
            processState = WAITING_FOR_WEIGHT;
            break;
            
        case WAITING_FOR_WEIGHT:
            if (weightReading.settling) {
                // Mid-settle peek once (~halfway) to show vibration dying down
                static bool midSettlePrinted = false;
                unsigned long settleElapsed = millis() - weightReading.startTime;
                if (!midSettlePrinted && settleElapsed >= (unsigned long)(SETTLE_TIME / 2)) {
                    readScaleDebug("mid-settle peek");
                    midSettlePrinted = true;
                }
                if (settleElapsed >= SETTLE_TIME) {
                    weightReading.settling = false;
                    weightReading.startTime = millis();
                    midSettlePrinted = false;
                    Serial.println("[SCALE] Settling complete — starting post-drop samples");
                    printScaleReading("locked pre-weight baseline", weightReading.preWeight, WEIGHT_SAMPLES);
                    readScaleDebug("first live reading after settle");
                }
            } else if (!weightReading.completed) {
                unsigned long now = millis();
                bool timeout = (now - weightReading.startTime >= MEASURE_TIMEOUT);

                if (weightReading.measureCount == 0) {
                    float sample = scale.get_units(WEIGHT_SAMPLES);
                    weightReading.measureSum = sample;
                    weightReading.measureCount = 1;
                    weightReading.lastMeasureTime = now;
                    Serial.printf("[SCALE] sample 1/%d: %.4f g | %.3f gr | delta vs pre: %.3f gr\n",
                                  NUM_MEASURE_READINGS, sample, sample * 15.4324f,
                                  (sample - weightReading.preWeight) * 15.4324f);
                } else if (weightReading.measureCount < NUM_MEASURE_READINGS) {
                    if ((now - weightReading.lastMeasureTime >= MEASURE_INTERVAL) || timeout) {
                        float sample = scale.get_units(WEIGHT_SAMPLES);
                        weightReading.measureSum += sample;
                        weightReading.measureCount++;
                        weightReading.lastMeasureTime = now;
                        Serial.printf("[SCALE] sample %d/%d: %.4f g | %.3f gr | delta vs pre: %.3f gr\n",
                                      weightReading.measureCount, NUM_MEASURE_READINGS,
                                      sample, sample * 15.4324f,
                                      (sample - weightReading.preWeight) * 15.4324f);
                        if (timeout) {
                            Serial.printf("[SCALE] measure timeout (%d ms) — stopping early at %d samples\n",
                                          MEASURE_TIMEOUT, weightReading.measureCount);
                        }
                    }
                }

                if (weightReading.measureCount >= NUM_MEASURE_READINGS || (timeout && weightReading.measureCount > 0)) {
                    float postWeight = weightReading.measureSum / (float)weightReading.measureCount;
                    float weightGrams = postWeight - weightReading.preWeight;
                    float weightGrains = weightGrams * 15.4324;
                    lastMeasuredWeight = weightGrains;

                    Serial.println("[SCALE] === weigh result ===");
                    printScaleReading("pre (baseline)", weightReading.preWeight, WEIGHT_SAMPLES);
                    printScaleReading("post (avg)", postWeight, weightReading.measureCount);
                    Serial.printf("[SCALE] pellet = post - pre: %.4f g | %.3f gr  (%d samples%s)\n",
                                  weightGrams, weightGrains, (int)weightReading.measureCount,
                                  timeout && weightReading.measureCount < NUM_MEASURE_READINGS ? ", TIMEOUT" : "");
                    Serial.printf("Measured weight: %.3f grains\n", weightGrains);

                    weightReading.completed = true;

                    if (weightGrains > MIN_VALID_WEIGHT) {
                        if (calCount < CALIBRATION_SAMPLES) {
                            handleCalibrationWeight(weightGrains);
                        } else {
                            handleNormalWeight(weightGrains);
                        }
                    } else {
                        Serial.println("[SCALE] no pellet detected (below MIN_VALID_WEIGHT)");
                        Serial.printf("Current dispense attempt: %d\n", dispenseAttempts);
                        if (++dispenseAttempts >= MAX_DISPENSE_ATTEMPTS) {
                            Serial.printf("Dispensing timeout after %d attempts\n", MAX_DISPENSE_ATTEMPTS);
                            dispenseAttempts = 0;
                            systemState = STOPPED;
                            processState = READY;
                            binEmpty = true;
                            lcd.clear();
                            lcd.setCursor(0, 0);
                            lcd.print("Check pellet bin");
                            lcd.setCursor(0, 1);
                            lcd.print("Press START when");
                            lcd.setCursor(0, 2);
                            lcd.print("refilled");
                            return;
                        } else {
                            processState = calCount < CALIBRATION_SAMPLES ? CALIBRATING : READY;
                        }
                    }
                }
            }
            break;
            
        case SORTING:
            if (needsSort) {
                Serial.printf("\nSorting pellet to bin %d\n", targetBin);
                sortPelletToBin(targetBin);
                delay(100);
                Serial.println("[SCALE] --- knocker / tare ---");
                readScaleDebug("before knocker (pellet still on pan)");
                Serial.println("Activating knocker");
                knockerServo.write(KNOCKER_STRIKE);
                delay(200);
                knockerServo.write(KNOCKER_REST);
                readScaleDebug("immediately after knocker (BEFORE tare)");

                Serial.println("[SCALE] calling scale.tare() NOW");
                scale.tare();
                readScaleDebug("immediately AFTER tare (empty should be ~0)");
                needsSort = false;
                saveState();
                readScaleDebug("after saveState() (empty check)");

                if (calCount >= CALIBRATION_SAMPLES) {
                    Serial.println("Moving to READY state");
                    processState = READY;
                } else {
                    Serial.println("Continuing calibration");
                    processState = CALIBRATING;
                }
                updateDisplay();
                Serial.printf("Current state: %s\n", getStatusMessage());
            }
            break;
            
        case READY:
        currentDisplayPage = 0;  // Force case 0 display during normal operation
            moveToNextHole();
            startNewReading();
            processState = WAITING_FOR_WEIGHT;
            break;
    }
}