#include "mechanics.h"
#include <AccelStepper.h>
#include <ESP32Servo.h>
#include "timing.h"

namespace mechanics {
namespace {

AccelStepper dispenser(AccelStepper::DRIVER, pins::DISPENSER_STEP, pins::DISPENSER_DIR);
AccelStepper sorter(AccelStepper::DRIVER, pins::SORTER_STEP, pins::SORTER_DIR);
Servo knocker;
int homingDirection = 1;

long binPosition(Bin bin) {
    return (long)(bin * sorter_cfg::STEPS_PER_BIN);
}

void moveDispenserBy(long steps) {
    dispenser.move(steps);
    dispenser.runToPosition();
}

}  // namespace

void begin() {
    pinMode(pins::DISPENSER_EN, OUTPUT);
    pinMode(pins::SORTER_EN, OUTPUT);
    digitalWrite(pins::DISPENSER_EN, LOW);  // enable drivers
    digitalWrite(pins::SORTER_EN, LOW);

    pinMode(pins::DISPENSER_SENSOR, INPUT);
    pinMode(pins::SORTER_HOME, INPUT_PULLUP);

    dispenser.setMaxSpeed(dispenser_cfg::SPEED);
    dispenser.setAcceleration(dispenser_cfg::ACCEL);

    sorter.setMaxSpeed(sorter_cfg::SPEED);
    sorter.setAcceleration(sorter_cfg::ACCEL);

    ESP32PWM::allocateTimer(0);
    ESP32PWM::allocateTimer(1);
    knocker.attach(pins::KNOCKER_SERVO);
    knocker.write(knocker_cfg::REST_DEG);
}

bool dispenseNext() {
    using namespace dispenser_cfg;

    // Creep forward until the index sensor sees the next hole.
    dispenser.setMaxSpeed(SPEED);
    uint32_t started = millis();
    long startPos = dispenser.currentPosition();
    while (digitalRead(pins::DISPENSER_SENSOR) == LOW) {
        dispenser.move(1);
        dispenser.run();
        if (millis() - started > TIMEOUT_MS) {
            Serial.println("Dispenser: index sensor not found");
            return false;
        }
    }
    logTime("dispenser to sensor", millis() - started);
    if (TIMING_LOG) {
        Serial.printf("[TIME]   (%ld steps to sensor)\n", dispenser.currentPosition() - startPos);
    }

    {
        ScopeTimer t("dispenser align");
        moveDispenserBy(ALIGN_STEPS);
    }

    // Quick wiggle to shake the pellet loose.
    {
        ScopeTimer t("dispenser wiggle");
        dispenser.setMaxSpeed(WIGGLE_SPEED);
        for (uint8_t i = 0; i < WIGGLE_COUNT; i++) {
            moveDispenserBy(-WIGGLE_STEPS);
            moveDispenserBy(WIGGLE_STEPS);
        }
        dispenser.setMaxSpeed(SPEED);
    }
    return true;
}

bool homeSorter(long backoffSteps) {
    using namespace sorter_cfg;

    // Sensor reads LOW when triggered. Drive until it changes state; if it
    // starts triggered, drive the other way to leave it.
    int startState = digitalRead(pins::SORTER_HOME);
    float speed = (startState == LOW) ? HOMING_SPEED : -HOMING_SPEED;
    homingDirection = speed > 0 ? 1 : -1;
    Serial.printf("Homing sorter (sensor %s)\n", startState == LOW ? "triggered" : "clear");

    sorter.setMaxSpeed(HOMING_SPEED);
    sorter.setSpeed(speed);
    uint32_t started = millis();
    while (digitalRead(pins::SORTER_HOME) == startState) {
        sorter.runSpeed();
        if (millis() - started > HOMING_TIMEOUT_MS) {
            Serial.println("Sorter: home sensor not found");
            sorter.setMaxSpeed(SPEED);
            return false;
        }
    }

    // Back off a little in the opposite direction.
    long edge = sorter.currentPosition();
    sorter.setSpeed(-speed);
    while (labs(sorter.currentPosition() - edge) < backoffSteps) {
        sorter.runSpeed();
    }

    sorter.setCurrentPosition(binPosition((Bin)HOME_BIN));
    sorter.setMaxSpeed(SPEED);
    Serial.println("Sorter homed");
    return true;
}

void moveSorterTo(Bin bin) {
    if (bin >= NUM_BINS) return;
    sorter.moveTo(binPosition(bin));
    sorter.runToPosition();
}

void jogSorter(long steps) {
    sorter.move(steps);
    sorter.runToPosition();
}

long sorterPosition() {
    return sorter.currentPosition();
}

long sorterBinPosition(Bin bin) {
    return binPosition(bin);
}

int sorterHomingDirection() {
    return homingDirection;
}

bool sorterHomeSensorTriggered() {
    return digitalRead(pins::SORTER_HOME) == LOW;
}

void knock() {
    knocker.write(knocker_cfg::STRIKE_DEG);
    delay(knocker_cfg::STRIKE_MS);
    knocker.write(knocker_cfg::REST_DEG);
}

}  // namespace mechanics
