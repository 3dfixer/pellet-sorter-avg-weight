#include "weigher.h"
#include <HX711.h>
#include "timing.h"

namespace weigher {
namespace {

using namespace scale_cfg;

HX711 hx711;

enum class Phase { Idle, Settling, Measuring };

Phase phase = Phase::Idle;
uint32_t weighStart = 0;
uint8_t readingCount = 0;
float readingSum = 0;  // grams

}  // namespace

void begin() {
    hx711.begin(pins::LOADCELL_DOUT, pins::LOADCELL_SCK);
    hx711.set_offset(OFFSET);
    hx711.set_scale(SCALE_FACTOR);
}

void zero() {
    uint32_t t0 = millis();
    long raw = hx711.read_average(ZERO_SAMPLES);
    float shiftGrams = (raw - hx711.get_offset()) / hx711.get_scale();
    hx711.set_offset(raw);
    Serial.printf("[SCALE] zeroed (moved %+.4f g | %+.3f gr since last zero)\n", shiftGrams,
                  shiftGrams * GRAMS_TO_GRAINS);
    logTime("zero", millis() - t0);
}

void start() {
    phase = Phase::Settling;
    weighStart = millis();
    readingCount = 0;
    readingSum = 0;
}

bool update(float& grains) {
    if (phase == Phase::Settling) {
        if (millis() - weighStart < SETTLE_MS) return false;
        logTime("settle", millis() - weighStart);
        phase = Phase::Measuring;
    }
    if (phase != Phase::Measuring) return false;

    uint32_t t0 = millis();
    float grams = hx711.get_units(SAMPLES_PER_READ);
    readingSum += grams;
    readingCount++;
    Serial.printf("[SCALE] reading %u/%u: %.4f g | %.3f gr  (took %lu ms)\n", readingCount,
                  MEASURE_READINGS, grams, grams * GRAMS_TO_GRAINS, millis() - t0);

    if (readingCount < MEASURE_READINGS) return false;

    grains = readingSum / readingCount * GRAMS_TO_GRAINS;
    phase = Phase::Idle;
    Serial.printf("[SCALE] pellet: %.3f gr\n", grains);
    logTime("weigh total", millis() - weighStart);
    return true;
}

}  // namespace weigher
