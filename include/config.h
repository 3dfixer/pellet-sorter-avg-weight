// All pin assignments and tuning values live here.
#pragma once
#include <Arduino.h>

// Log how long each step of the cycle takes ("[TIME]" lines on Serial). Handy when tuning.
constexpr bool TIMING_LOG = false;

// ---------------------------------------------------------------------------
// Pins
// ---------------------------------------------------------------------------
namespace pins {
constexpr uint8_t LOADCELL_DOUT     = 16;
constexpr uint8_t LOADCELL_SCK      = 17;
constexpr uint8_t START_BUTTON      = 23;  // to GND, internal pull-up
constexpr uint8_t DISPENSER_STEP    = 26;
constexpr uint8_t DISPENSER_DIR     = 25;
constexpr uint8_t DISPENSER_EN      = 33;  // LOW = enabled
constexpr uint8_t DISPENSER_SENSOR  = 34;  // HIGH at index position (input-only pin, needs external pull-down)
constexpr uint8_t SORTER_STEP       = 14;
constexpr uint8_t SORTER_DIR        = 27;
constexpr uint8_t SORTER_EN         = 32;  // LOW = enabled
constexpr uint8_t SORTER_HOME       = 4;   // home sensor, internal pull-up
constexpr uint8_t KNOCKER_SERVO     = 18;
constexpr uint8_t I2C_SDA           = 21;
constexpr uint8_t I2C_SCL           = 22;
}  // namespace pins

// ---------------------------------------------------------------------------
// Load cell
// ---------------------------------------------------------------------------
// The HX711 runs at 10 samples/s, so every 25 samples take about 2.5 s.
// Accuracy depends on the total number of samples, so these counts are the
// main trade-off between speed and accuracy.
namespace scale_cfg {
// Startup zero only; the scale is re-zeroed before every pellet, so drift here doesn't matter.
constexpr long  OFFSET              = 3809484;
constexpr float SCALE_FACTOR        = 31524.972656f;  // raw counts per gram (this one DOES matter)
constexpr float GRAMS_TO_GRAINS     = 15.4324f;

constexpr uint32_t PRE_ZERO_DELAY_MS = 1000; // let the pan stop moving after the knock before zeroing
constexpr int      ZERO_SAMPLES     = 25;    // samples averaged for the empty-pan zero
constexpr uint32_t SETTLE_MS        = 1800;  // wait after a pellet drops before measuring
constexpr int      SAMPLES_PER_READ = 25;    // samples per weighing reading
constexpr uint8_t  MEASURE_READINGS = 2;     // readings averaged for the pellet weight
}  // namespace scale_cfg

// ---------------------------------------------------------------------------
// Sorting
// ---------------------------------------------------------------------------
enum Bin : uint8_t {
    BIN_VERY_LIGHT = 0,
    BIN_LIGHT,
    BIN_TARGET,
    BIN_HEAVY,
    BIN_VERY_HEAVY,
    BIN_REJECT,  // calibration pellets and doubles
    NUM_BINS
};

namespace sort_cfg {
constexpr float MIN_PELLET_GRAINS   = 0.1f * scale_cfg::GRAMS_TO_GRAINS;  // below this = nothing dispensed
constexpr float TARGET_TOLERANCE    = 0.006f;  // within +/-0.6% of target -> Target bin
constexpr float OUTER_TOLERANCE     = 0.030f;  // within +/-3.0% -> Light/Heavy, beyond -> Very Light/Heavy
constexpr float DOUBLE_PELLET_RATIO = 1.7f;    // heavier than target x this = two pellets -> Reject bin
constexpr uint8_t CALIBRATION_SAMPLES = 20;    // pellets weighed to find the target weight
constexpr uint8_t MAX_EMPTY_DISPENSES = 40;    // consecutive empty dispenses before "out of pellets"
}  // namespace sort_cfg

// ---------------------------------------------------------------------------
// Dispenser stepper (feeds one pellet per hole)
// ---------------------------------------------------------------------------
namespace dispenser_cfg {
constexpr float    SPEED            = 70;
constexpr float    ACCEL            = 1500;
constexpr long     ALIGN_STEPS      = 40;    // steps past the sensor to line up the hole
constexpr float    WIGGLE_SPEED     = 2800;
constexpr long     WIGGLE_STEPS     = 3;
constexpr uint8_t  WIGGLE_COUNT     = 4;
constexpr uint32_t TIMEOUT_MS       = 60000; // sensor not seen in this time = jam
}  // namespace dispenser_cfg

// ---------------------------------------------------------------------------
// Bin sorter stepper (rotates the chute to a bin)
// ---------------------------------------------------------------------------
namespace sorter_cfg {
constexpr int      STEPS_PER_REV    = 400;
constexpr float    BIN_ANGLE_DEG    = 38;
constexpr float    STEPS_PER_BIN    = STEPS_PER_REV * (BIN_ANGLE_DEG / 360.0f);
constexpr float    SPEED            = 400;
constexpr float    ACCEL            = 3000;
constexpr float    HOMING_SPEED     = 500;
constexpr long     HOME_BACKOFF_STEPS = 55;
constexpr uint8_t  HOME_BIN         = BIN_TARGET;  // chute position when the home sensor releases
constexpr uint32_t HOMING_TIMEOUT_MS = 20000;
}  // namespace sorter_cfg

// ---------------------------------------------------------------------------
// Knocker servo (sweeps the pellet off the scale pan)
// ---------------------------------------------------------------------------
namespace knocker_cfg {
constexpr int      REST_DEG         = 10;
constexpr int      STRIKE_DEG       = 70;
constexpr uint32_t STRIKE_MS        = 200;
}  // namespace knocker_cfg

// ---------------------------------------------------------------------------
// User interface
// ---------------------------------------------------------------------------
namespace ui_cfg {
constexpr uint8_t  LCD_ADDRESS      = 0x27;
constexpr uint8_t  LCD_COLS         = 20;
constexpr uint8_t  LCD_ROWS         = 4;
constexpr uint32_t SPLASH_MIN_MS    = 10000;
constexpr uint32_t STATS_PAGE_MS    = 5000;  // paused screen alternates averages/totals
constexpr uint32_t LONG_PRESS_MS    = 5000;  // hold START this long = safe shutdown
constexpr uint32_t DEBOUNCE_MS      = 30;
constexpr uint32_t PRESS_LOCKOUT_MS = 250;   // ignore presses this soon after the last one
}  // namespace ui_cfg
