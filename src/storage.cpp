#include "storage.h"
#include <Preferences.h>

namespace storage {
namespace {

constexpr const char* NAMESPACE = "pelletsorter";
constexpr const char* KEY = "run";
constexpr uint32_t FORMAT_VERSION = 2;  // bump if SavedRun changes

// Stored as a single blob: one flash write per save.
struct SavedRun {
    uint32_t version;
    bool inProgress;
    bool calibrated;
    float targetGrains;
    uint32_t sortedPellets;
    uint32_t binCounts[NUM_BINS];
    float binGrains[NUM_BINS];
};

Preferences prefs;

void write(const SavedRun& run) {
    prefs.begin(NAMESPACE, false);
    prefs.putBytes(KEY, &run, sizeof(run));
    prefs.end();
}

bool read(SavedRun& run) {
    prefs.begin(NAMESPACE, true);
    size_t len = prefs.getBytes(KEY, &run, sizeof(run));
    prefs.end();
    return len == sizeof(run) && run.version == FORMAT_VERSION;
}

}  // namespace

void save(const SorterStats& stats) {
    SavedRun run = {};
    run.version = FORMAT_VERSION;
    run.inProgress = true;
    run.calibrated = stats.calibrated;
    run.targetGrains = stats.targetGrains;
    run.sortedPellets = stats.sortedPellets;
    for (uint8_t i = 0; i < NUM_BINS; i++) {
        run.binCounts[i] = stats.bins[i].count;
        run.binGrains[i] = stats.bins[i].totalGrains;
    }
    write(run);
}

void markCleanShutdown() {
    SavedRun run;
    if (!read(run)) run = {FORMAT_VERSION};
    run.inProgress = false;
    write(run);
}

bool loadInterruptedRun(SorterStats& stats) {
    SavedRun run;
    if (!read(run) || !run.inProgress || !run.calibrated || run.targetGrains <= 0) return false;

    stats.calibrated = true;
    stats.targetGrains = run.targetGrains;
    stats.sortedPellets = run.sortedPellets;
    for (uint8_t i = 0; i < NUM_BINS; i++) {
        stats.bins[i].count = run.binCounts[i];
        stats.bins[i].totalGrains = run.binGrains[i];
    }
    return true;
}

}  // namespace storage
