// Automatic Pellet Weigher
//
// Each cycle: the empty scale is zeroed, the dispenser drops one pellet on
// it, it is weighed, the sorter chute turns to the right bin, and the knocker
// sweeps the pellet off the pan. The first CALIBRATION_SAMPLES pellets set the target weight
// (they go to the Calib bin); after that, pellets are sorted by how far they
// are from the target.
//
// START button: short press = start / pause / resume.
//               hold 5 s     = save and show "Safe to power off".
//
// If power is lost mid-run, the next boot resumes with the saved target
// weight and totals.

#include <Arduino.h>
#include "button.h"
#include "config.h"
#include "display.h"
#include "mechanics.h"
#include "stats.h"
#include "storage.h"
#include "timing.h"
#include "weigher.h"

namespace {

enum class RunState { Idle, Running, Paused, OutOfPellets, Fault, ShutDown };
enum class Step { Zero, Dispense, Weigh, Sort };

Button startButton(pins::START_BUTTON);
SorterStats stats;
Calibration calibration;

RunState runState = RunState::Idle;
Step step = Step::Zero;
bool pauseRequested = false;  // pause once the current pellet has been sorted

Bin destination = BIN_TARGET;  // bin for the pellet on the scale / last pellet
float lastGrains = 0;
uint8_t emptyDispenses = 0;

bool showTotals = false;  // paused screen: averages or totals
uint32_t pageShownAt = 0;

uint32_t cycleStart = 0;  // for TIMING_LOG: when the current pellet's cycle began
uint32_t sortedSinceStart = 0;
uint32_t runStart = 0;

// ---------------------------------------------------------------------------
// Screens
// ---------------------------------------------------------------------------

const char* statusText() {
    if (pauseRequested) return "Pausing...";
    switch (step) {
        case Step::Zero:     return "Zeroing";
        case Step::Dispense: return "Dispensing";
        case Step::Weigh:    return "Weighing";
        case Step::Sort:     return "Sorting";
    }
    return "";
}

void showRunningScreen() {
    if (calibration.complete()) {
        display::showRunning(stats, destination, lastGrains, statusText());
    } else {
        display::showCalibrating(calibration, lastGrains, statusText());
    }
}

void setStep(Step next) {
    step = next;
    showRunningScreen();
}

// ---------------------------------------------------------------------------
// Run states
// ---------------------------------------------------------------------------

void enterState(RunState next) {
    runState = next;
    switch (next) {
        case RunState::Idle:
            display::showPressStart();
            break;
        case RunState::Running:
            Serial.println("Running");
            runStart = 0;  // restart the pellets/minute average (excludes paused time)
            sortedSinceStart = 0;
            showRunningScreen();
            break;
        case RunState::Paused:
            Serial.println("Paused");
            showTotals = false;
            pageShownAt = millis();
            display::showPaused(stats, showTotals);
            break;
        case RunState::OutOfPellets:
            Serial.println("Out of pellets");
            display::showOutOfPellets();
            break;
        case RunState::ShutDown:
            Serial.println("Shut down");
            storage::markCleanShutdown();
            display::showShutdown(stats);
            break;
        case RunState::Fault:
            break;  // see fault()
    }
}

void fault(const char* what) {
    Serial.printf("FAULT: %s\n", what);
    runState = RunState::Fault;
    display::showFault(what);
}

void handleButton() {
    switch (startButton.update()) {
        case Button::Event::LongPress:
            if (runState != RunState::Fault && runState != RunState::ShutDown) {
                enterState(RunState::ShutDown);
            }
            break;

        case Button::Event::ShortPress:
            switch (runState) {
                case RunState::Idle:
                case RunState::Paused:
                case RunState::OutOfPellets:
                    emptyDispenses = 0;
                    pauseRequested = false;
                    enterState(RunState::Running);
                    break;
                case RunState::Running:
                    pauseRequested = !pauseRequested;  // a second press cancels the pause
                    showRunningScreen();
                    break;
                default:
                    break;
            }
            break;

        case Button::Event::None:
            break;
    }
}

// ---------------------------------------------------------------------------
// Weighing and sorting
// ---------------------------------------------------------------------------

void finishCalibration() {
    float target = calibration.computeTarget();
    if (target <= 0) {
        Serial.println("Calibration failed, starting again");
        calibration.reset();
        return;
    }
    stats.targetGrains = target;
    stats.calibrated = true;
    display::showCalibrationDone(target);
    delay(2000);
    storage::save(stats);
}

// Record a weighed pellet and decide which bin it goes to.
Bin chooseBin(float grains) {
    if (!calibration.complete()) {
        calibration.addSample(grains);
        stats.record(BIN_REJECT, grains);
        Serial.printf("Calibration sample %u/%u: %.3f gr\n", calibration.count(),
                      sort_cfg::CALIBRATION_SAMPLES, grains);
        if (calibration.complete()) finishCalibration();
        return BIN_REJECT;
    }

    Bin bin = stats.classify(grains);
    stats.record(bin, grains);
    Serial.printf("Pellet %.3f gr (%+.2f%%) -> bin %u %s\n", grains,
                  (grains - stats.targetGrains) / stats.targetGrains * 100, bin,
                  SorterStats::binName(bin));
    return bin;
}

void runCycle() {
    switch (step) {
        case Step::Zero:
            if (TIMING_LOG) Serial.println("\n[TIME] ---------- new cycle ----------");
            cycleStart = millis();
            if (runStart == 0) runStart = cycleStart;
            delay(scale_cfg::PRE_ZERO_DELAY_MS);
            weigher::zero();
            setStep(Step::Dispense);
            break;

        case Step::Dispense: {
            uint32_t t0 = millis();
            if (!mechanics::dispenseNext()) {
                fault("Dispenser jammed");
                return;
            }
            logTime("dispense total", millis() - t0);
            weigher::start();
            setStep(Step::Weigh);
            break;
        }

        case Step::Weigh: {
            float grains;
            if (!weigher::update(grains)) return;
            lastGrains = grains;

            if (grains <= sort_cfg::MIN_PELLET_GRAINS) {
                Serial.printf("No pellet (empty dispense %u/%u)\n", emptyDispenses + 1,
                              sort_cfg::MAX_EMPTY_DISPENSES);
                // Knock anyway (into the Calib bin) to clear any fragment and
                // keep the cycle the same as a normal one before re-zeroing.
                mechanics::moveSorterTo(BIN_REJECT);
                mechanics::knock();
                logTime("CYCLE TOTAL (empty)", millis() - cycleStart);
                if (++emptyDispenses >= sort_cfg::MAX_EMPTY_DISPENSES) {
                    step = Step::Zero;
                    enterState(RunState::OutOfPellets);
                } else {
                    setStep(Step::Zero);
                }
                return;
            }

            emptyDispenses = 0;
            destination = chooseBin(grains);
            setStep(Step::Sort);
            break;
        }

        case Step::Sort: {
            {
                ScopeTimer t("sorter move + 100ms");
                mechanics::moveSorterTo(destination);
                delay(100);
            }
            {
                ScopeTimer t("knock");
                mechanics::knock();
            }
            storage::save(stats);

            if (TIMING_LOG) {
                sortedSinceStart++;
                uint32_t now = millis();
                logTime("CYCLE TOTAL", now - cycleStart);
                Serial.printf("[TIME] average over %lu pellets: %lu ms/pellet\n",
                              (unsigned long)sortedSinceStart,
                              (unsigned long)((now - runStart) / sortedSinceStart));
            }

            step = Step::Zero;
            if (pauseRequested) {
                pauseRequested = false;
                enterState(RunState::Paused);
            } else {
                showRunningScreen();
            }
            break;
        }
    }
}

}  // namespace

// ---------------------------------------------------------------------------

void setup() {
    Serial.begin(115200);
    display::begin();
    display::showSplash();
    uint32_t splashStart = millis();

    startButton.begin();
    weigher::begin();
    mechanics::begin();

    if (!mechanics::homeSorter()) {
        fault("Sorter not homing");
        return;
    }
    mechanics::moveSorterTo(BIN_REJECT);

    // Clear the pan, advance the dispenser one hole, and clear the pan again.
    delay(100);
    mechanics::knock();
    if (!mechanics::dispenseNext()) {
        fault("Dispenser jammed");
        return;
    }
    delay(3000);  // let the pellet land (hidden behind the splash screen anyway)
    mechanics::knock();

    uint32_t elapsed = millis() - splashStart;
    if (elapsed < ui_cfg::SPLASH_MIN_MS) delay(ui_cfg::SPLASH_MIN_MS - elapsed);

    if (storage::loadInterruptedRun(stats)) {
        Serial.printf("Resuming run: target %.3f gr, %lu sorted\n", stats.targetGrains,
                      (unsigned long)stats.sortedPellets);
        calibration.markComplete();
        display::showResuming(stats);
        delay(2000);
        enterState(RunState::Running);
    } else {
        enterState(RunState::Idle);
    }
}

void loop() {
    handleButton();

    switch (runState) {
        case RunState::Running:
            runCycle();
            break;

        case RunState::Paused:
            if (millis() - pageShownAt >= ui_cfg::STATS_PAGE_MS) {
                showTotals = !showTotals;
                pageShownAt = millis();
                display::showPaused(stats, showTotals);
            }
            break;

        default:
            break;
    }
}
