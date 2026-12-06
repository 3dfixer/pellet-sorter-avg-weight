// Running totals per bin, the target weight, and the calibration that finds it.
#pragma once
#include "config.h"

struct BinStats {
    uint32_t count = 0;
    float totalGrains = 0;

    float average() const { return count ? totalGrains / count : 0.0f; }
};

struct SorterStats {
    BinStats bins[NUM_BINS];
    uint32_t sortedPellets = 0;  // pellets sorted against the target (excludes Reject bin)
    float targetGrains = 0;
    bool calibrated = false;

    void record(Bin bin, float grains) {
        bins[bin].count++;
        bins[bin].totalGrains += grains;
        if (bin != BIN_REJECT) sortedPellets++;
    }

    // Which bin a pellet of this weight belongs in (requires calibrated == true).
    Bin classify(float grains) const {
        using namespace sort_cfg;
        if (grains > targetGrains * DOUBLE_PELLET_RATIO) return BIN_REJECT;

        float deviation = (grains - targetGrains) / targetGrains;
        if (deviation < -OUTER_TOLERANCE)  return BIN_VERY_LIGHT;
        if (deviation < -TARGET_TOLERANCE) return BIN_LIGHT;
        if (deviation <= TARGET_TOLERANCE) return BIN_TARGET;
        if (deviation <= OUTER_TOLERANCE)  return BIN_HEAVY;
        return BIN_VERY_HEAVY;
    }

    static const char* binName(Bin bin) {
        static const char* const names[NUM_BINS] = {
            "VLight", "Light", "Target", "Heavy", "VHeavy", "Calib"};
        return bin < NUM_BINS ? names[bin] : "?";
    }
};

class Calibration {
public:
    void reset() { count_ = 0; }
    bool complete() const { return count_ >= sort_cfg::CALIBRATION_SAMPLES; }
    uint8_t count() const { return count_; }
    float lastSample() const { return count_ ? samples_[count_ - 1] : 0.0f; }
    void markComplete() { count_ = sort_cfg::CALIBRATION_SAMPLES; }

    void addSample(float grains) {
        if (!complete()) samples_[count_++] = grains;
    }

    // Mean of the samples, ignoring any that look like two pellets.
    // Returns 0 if there are no usable samples.
    float computeTarget() const {
        float sum = 0;
        for (uint8_t i = 0; i < count_; i++) sum += samples_[i];
        if (count_ == 0) return 0;
        float roughMean = sum / count_;

        float goodSum = 0;
        uint8_t good = 0;
        for (uint8_t i = 0; i < count_; i++) {
            if (samples_[i] > roughMean * sort_cfg::DOUBLE_PELLET_RATIO) {
                Serial.printf("Calibration sample %u (%.3f gr) ignored as outlier\n", i, samples_[i]);
                continue;
            }
            goodSum += samples_[i];
            good++;
        }
        if (good == 0) return 0;

        float target = goodSum / good;
        Serial.printf("Target weight: %.3f gr (from %u samples)\n", target, good);
        return target;
    }

private:
    float samples_[sort_cfg::CALIBRATION_SAMPLES] = {};
    uint8_t count_ = 0;
};
