// Everything shown on the 20x4 LCD.
#pragma once
#include "stats.h"

namespace display {

void begin();

void showSplash();
void showPressStart();
void showResuming(const SorterStats& stats);
void showRunning(const SorterStats& stats, Bin lastBin, float lastGrains, const char* status);
void showCalibrating(const Calibration& cal, float lastGrains, const char* status);
void showCalibrationDone(float targetGrains);
void showPaused(const SorterStats& stats, bool showTotals);
void showOutOfPellets();
void showFault(const char* what);
void showShutdown(const SorterStats& stats);
void showLines(const char* l0, const char* l1 = "", const char* l2 = "", const char* l3 = "");

}  // namespace display
