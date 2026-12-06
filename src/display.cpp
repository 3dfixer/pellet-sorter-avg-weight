#include "display.h"
#include <LiquidCrystal_I2C.h>
#include <Wire.h>
#include <stdarg.h>

namespace display {
namespace {

using namespace ui_cfg;

LiquidCrystal_I2C lcd(LCD_ADDRESS, LCD_COLS, LCD_ROWS);

// Text for each row of the next screen.
char rows[LCD_ROWS][LCD_COLS + 1];

void clearRows() {
    for (auto& row : rows) row[0] = '\0';
}

void setRow(uint8_t row, const char* format, ...) {
    va_list args;
    va_start(args, format);
    vsnprintf(rows[row], sizeof(rows[row]), format, args);
    va_end(args);
}

void setRowCentered(uint8_t row, const char* text) {
    int pad = (LCD_COLS - (int)strlen(text)) / 2;
    setRow(row, "%*s%s", pad > 0 ? pad : 0, "", text);
}

// Write all rows, padding with spaces so old text is overwritten.
// (No lcd.clear(), so the screen doesn't flicker.)
void flush() {
    for (uint8_t r = 0; r < LCD_ROWS; r++) {
        lcd.setCursor(0, r);
        lcd.print(rows[r]);
        for (size_t c = strlen(rows[r]); c < LCD_COLS; c++) lcd.print(' ');
    }
}

}  // namespace

void begin() {
    Wire.begin(pins::I2C_SDA, pins::I2C_SCL);
    lcd.init();
    lcd.backlight();
}

void showSplash() {
    clearRows();
    setRowCentered(0, "Automatic");
    setRowCentered(1, "Pellet Weigher");
    setRowCentered(2, "by");
    setRowCentered(3, "Izzy Edmunds");
    flush();
}

void showPressStart() {
    clearRows();
    setRow(0, "Press START");
    setRow(1, "to begin...");
    flush();
}

void showResuming(const SorterStats& stats) {
    clearRows();
    setRow(0, "Power was lost");
    setRow(1, "Resuming...");
    setRow(2, "Target: %.3f gr", stats.targetGrains);
    setRow(3, "Sorted: %lu", (unsigned long)stats.sortedPellets);
    flush();
}

void showRunning(const SorterStats& stats, Bin lastBin, float lastGrains, const char* status) {
    clearRows();
    setRow(0, "Running Tot:%lu", (unsigned long)stats.sortedPellets);
    setRow(1, "Target: %.3f gr", stats.targetGrains);
    setRow(2, "bin%u weight %.3fgr", (unsigned)lastBin, lastGrains);
    setRow(3, "Status: %s", status);
    flush();
}

void showCalibrating(const Calibration& cal, float lastGrains, const char* status) {
    clearRows();
    setRow(0, "Calibration: %u/%u", cal.count(), sort_cfg::CALIBRATION_SAMPLES);
    setRow(1, "Weight: %.3f gr", lastGrains);
    if (cal.count() > 0) setRow(2, "Last: %.3f gr", cal.lastSample());
    setRow(3, "Status: %s", status);
    flush();
}

void showCalibrationDone(float targetGrains) {
    clearRows();
    setRow(0, "Calibration Done");
    setRow(1, "Target: %.3f gr", targetGrains);
    flush();
}

void showPaused(const SorterStats& stats, bool showTotals) {
    const BinStats* b = stats.bins;
    clearRows();
    if (showTotals) {
        setRow(0, "Bin Totals:");
        setRow(1, "VL:%lu L:%lu", (unsigned long)b[BIN_VERY_LIGHT].count, (unsigned long)b[BIN_LIGHT].count);
        setRow(2, "T:%lu H:%lu", (unsigned long)b[BIN_TARGET].count, (unsigned long)b[BIN_HEAVY].count);
        setRow(3, "VH:%lu Cal:%lu", (unsigned long)b[BIN_VERY_HEAVY].count, (unsigned long)b[BIN_REJECT].count);
    } else {
        setRow(0, "Bin Averages (gr):");
        setRow(1, "VL:%.2f L:%.2f", b[BIN_VERY_LIGHT].average(), b[BIN_LIGHT].average());
        setRow(2, "T:%.2f H:%.2f", b[BIN_TARGET].average(), b[BIN_HEAVY].average());
        setRow(3, "VH:%.2f", b[BIN_VERY_HEAVY].average());
    }
    flush();
}

void showOutOfPellets() {
    clearRows();
    setRow(0, "Check pellet bin");
    setRow(1, "Press START when");
    setRow(2, "refilled");
    flush();
}

void showFault(const char* what) {
    clearRows();
    setRow(0, "FAULT:");
    setRow(1, "%s", what);
    setRow(2, "Fix, then power");
    setRow(3, "cycle the machine");
    flush();
}

void showShutdown(const SorterStats& stats) {
    clearRows();
    setRow(0, "Safe to power off");
    setRow(1, "Total Pellets:");
    setRow(2, "%lu", (unsigned long)stats.sortedPellets);
    flush();
}

void showLines(const char* l0, const char* l1, const char* l2, const char* l3) {
    const char* lines[LCD_ROWS] = {l0, l1, l2, l3};
    for (uint8_t r = 0; r < LCD_ROWS; r++) setRow(r, "%s", lines[r]);
    flush();
}

}  // namespace display
