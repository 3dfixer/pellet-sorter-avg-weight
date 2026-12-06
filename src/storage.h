// Saves progress to flash so a run can resume after an unexpected power loss.
#pragma once
#include "stats.h"

namespace storage {

// Save the current stats and mark the run as "in progress".
void save(const SorterStats& stats);

// Mark the run as finished cleanly (long-press shutdown), so the next boot starts fresh.
void markCleanShutdown();

// If the last run was calibrated and lost power mid-run, load its stats and return true.
bool loadInterruptedRun(SorterStats& stats);

}  // namespace storage
